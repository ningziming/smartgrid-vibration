"""Offline geometry fitting. Does not access serial, firmware or animation settings."""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
import statistics


def read_csv(path, required):
    with Path(path).open(encoding='utf-8-sig', newline='') as stream:
        reader = csv.DictReader(stream)
        fields = reader.fieldnames or []
        if len(fields) != len(set(fields)) or not set(required) <= set(fields):
            raise ValueError(f'{path}: missing or duplicate column names')
        rows = list(reader)
        if any(None in row or any(v is None for v in row.values()) for row in rows):
            raise ValueError(f'{path}: invalid column count')
        return [{k: v.strip() for k, v in row.items()} for row in rows
                if any(v.strip() for v in row.values())]


def write_csv(path, fields, rows):
    with Path(path).open('x', encoding='utf-8-sig', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)


def number(value, name, positive=False):
    try:
        result = float(value)
    except (ValueError, TypeError):
        raise ValueError(f'{name}: expected a measured number, got {value!r}') from None
    if not math.isfinite(result) or (positive and result <= 0):
        raise ValueError(f'{name}: must be finite' + (' and positive' if positive else ''))
    return result


def fit_repeat(rows, length):
    points = {}
    for row in rows:
        index = number(row['point_index'], 'point_index')
        if not index.is_integer() or not 0 <= index <= 8 or int(index) in points:
            raise ValueError('Each repeat needs unique point_index 0..8')
        index = int(index)
        x = number(row['x_mm'], 'x_mm')
        drop = number(row['drop_mm'], 'drop_mm')
        delta = number(row['reference_uncertainty_mm'], 'reference_uncertainty_mm', True)
        if not 0 <= x <= length:
            raise ValueError('x_mm must be within measured span [0, L_mm]')
        points[index] = (x, drop, delta)
    if set(points) != set(range(9)):
        raise ValueError('Each repeat must contain all nine points')
    if points[0][0] != 0 or not math.isclose(points[8][0], length, abs_tol=1e-6):
        raise ValueError('Endpoint x coordinates must be 0 and L_mm')
    if any(points[i][0] >= points[i+1][0] for i in range(8)):
        raise ValueError('x_mm must increase with point_index')
    # Index identifies the reserved test set; actual measured x drives the fit.
    if any(abs(points[i][0]/length - i/8) > 1/32 for i in range(1,8)):
        raise ValueError('A marker is outside its nominal position +/- L/32')
    delta = max(p[2] for p in points.values())
    center = points[4][1]
    if center <= 0:
        raise ValueError('Measured central drop must be positive')
    h = {i: 4*(p[0]/length)*(1-p[0]/length) for i,p in points.items()}
    train = (2,4,6)
    sag = sum(h[i]*points[i][1] for i in train)/sum(h[i]**2 for i in train)
    residual = {i: points[i][1] - sag*h[i] for i in points}
    tolerance = max(2*delta, .05*center)
    error = max(abs(residual[i]) for i in (1,3,5,7))
    train_error = max(abs(residual[i]) for i in train)
    endpoint_error = max(abs(points[i][1]) for i in (0,8))
    reasons=[]
    if delta > .05*center + 1e-10:
        reasons.append('REFERENCE_TOO_COARSE')
    if error > tolerance + 1e-10:
        reasons.append('HOLDOUT_ERROR')
    if train_error > tolerance + 1e-10:
        reasons.append('TRAIN_SHAPE_ERROR')
    if endpoint_error > 2*delta + 1e-10:
        reasons.append('ENDPOINT_DATUM_ERROR')
    result = dict(S_mm=sag, central_drop_mm=center, delta_mm=delta,
                  tolerance_mm=tolerance, validation_max_error_mm=error,
                  training_max_error_mm=train_error, endpoint_error_mm=endpoint_error,
                  repeat_valid=not reasons, reason=';'.join(reasons))
    detail=[dict(point_index=i, role='endpoint' if i in (0,8) else
                 'fit' if i in train else 'validation', x_mm=points[i][0],
                 drop_mm=points[i][1], predicted_drop_mm=sag*h[i], residual_mm=residual[i])
            for i in range(9)]
    return result, detail


def evaluate(conditions, geometry):
    ids=[r['condition_id'] for r in conditions]
    if not ids or any(not i for i in ids) or len(set(ids)) != len(ids):
        raise ValueError('conditions requires unique nonempty condition_id')
    if any(r['condition_id'] not in ids or not r['repeat_id'] for r in geometry):
        raise ValueError('Unknown condition_id or empty repeat_id in geometry')
    summaries, repeats, details = [], [], []
    for condition in conditions:
        cid=condition['condition_id']
        rows=[r for r in geometry if r['condition_id']==cid]
        summary=dict(condition_id=cid,L_mm='',S_mm='',validation_max_error_mm='',
                     model_valid='',status='PENDING',repeat_count=0,S_range_mm='',
                     acceptance_mm='',reason='MISSING_MEASUREMENTS')
        summaries.append(summary)
        required=('x_mm','drop_mm','reference_uncertainty_mm')
        if not condition['L_mm'] or not rows or any(not r[k] for r in rows for k in required):
            continue
        length=number(condition['L_mm'],'L_mm',True)
        summary['L_mm']=length
        group=[]
        for rid in sorted(set(r['repeat_id'] for r in rows)):
            subset=[r for r in rows if r['repeat_id']==rid]
            if len(subset) != 9:
                summary['reason']='INCOMPLETE_NINE_POINT_REPEAT'
                break
            result, points = fit_repeat(subset,length)
            record=dict(condition_id=cid,repeat_id=rid,**result)
            group.append(record)
            repeats.append(record)
            details.extend(dict(condition_id=cid,repeat_id=rid,**p) for p in points)
        else:
            summary['repeat_count']=len(group)
            if len(group)<3:
                summary['reason']='NEED_THREE_REPEATS'
                continue
            if condition['endpoints_level'] not in ('yes','no') or condition['installation_review'] not in ('symmetric','asymmetric','local_kink'):
                summary['reason']='NEED_INSTALLATION_REVIEW'
                continue
            if not condition['reference_method'] or not condition['uncertainty_basis'] or not condition['photo_file']:
                summary['reason']='NEED_REFERENCE_EVIDENCE'
                continue
            spread=max(r['S_mm'] for r in group)-min(r['S_mm'] for r in group)
            tolerance=min(r['tolerance_mm'] for r in group)
            reasons=sorted(set(r['reason'] for r in group if r['reason']))
            if condition['endpoints_level'] != 'yes': reasons.append('ENDPOINTS_NOT_LEVEL')
            if condition['installation_review'] != 'symmetric': reasons.append('MODEL_NOT_APPLICABLE')
            if spread>tolerance+1e-10: reasons.append('REPEAT_SPREAD')
            summary.update(S_mm=statistics.mean(r['S_mm'] for r in group),
                           validation_max_error_mm=max(r['validation_max_error_mm'] for r in group),
                           model_valid=not reasons,status='PASS' if not reasons else 'FAIL',
                           S_range_mm=spread,acceptance_mm=tolerance,reason=';'.join(reasons))
    return summaries,repeats,details


def fit_files(condition_file, geometry_file, out):
    conditions=read_csv(condition_file, ['condition_id','L_mm','endpoints_level',
        'installation_review','reference_method','uncertainty_basis','photo_file'])
    geometry=read_csv(geometry_file, ['condition_id','repeat_id','point_index',
        'x_mm','drop_mm','reference_uncertainty_mm'])
    summaries,repeats,details=evaluate(conditions,geometry)
    out=Path(out)
    # A fresh output directory protects earlier results and raw observations.
    out.mkdir(parents=True,exist_ok=False)
    write_csv(out/'baseline_results.csv',list(summaries[0]),summaries)
    if repeats: write_csv(out/'repeat_results.csv',list(repeats[0]),repeats)
    if details: write_csv(out/'point_predictions.csv',list(details[0]),details)
    provenance={str(Path(p).resolve()):hashlib.sha256(Path(p).read_bytes()).hexdigest()
                for p in (condition_file,geometry_file,Path(__file__))}
    (out/'input_hashes.json').write_text(json.dumps(provenance,indent=2,ensure_ascii=False),encoding='utf-8')
    report=['# 静态基准离线拟合结果','',
        '本报告只验证静态几何，不修改动画，不估计实时位置。',
        'PASS=满足本项目初步目标；FAIL=未满足；PENDING=缺少测量或人工安装审核。',
        '空白 model_valid 不是通过。存在局部折弯时，即使九个测点误差小，也不能认定整条导线适用。','',
        '| 工况 | 状态 | L/mm | S/mm | 验证最大误差/mm | 原因 |',
        '|---|---|---:|---:|---:|---|']
    def fmt(value):
        return f'{value:.4f}' if isinstance(value,float) else str(value)
    for r in summaries:
        report.append('| '+' | '.join(fmt(r[k]) for k in ('condition_id','status','L_mm','S_mm','validation_max_error_mm','reason'))+' |')
    report += ['', '拟合点固定为 point_index=2、4、6；独立验证点为1、3、5、7。',
        'S为三次或更多重复拟合结果的均值；验收使用各次独立结果，不用平均值掩盖重复性误差。',
        '条件公差取各重复公差的最小值；delta取该次九个测点不确定度的最大值。',
        '参考证据和安装状态由实验人员核实，工具不读取照片判断是否真的对称。',
        '无测量数据时先确认设备；通过后再单独安排静态基准接入动画。']
    (out/'report.md').write_text('\n'.join(report)+'\n',encoding='utf-8')
    return summaries


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--conditions',required=True,type=Path)
    parser.add_argument('--geometry',required=True,type=Path)
    parser.add_argument('--out',required=True,type=Path)
    args=parser.parse_args()
    try:
        results=fit_files(args.conditions,args.geometry,args.out)
    except (ValueError,OSError) as exc:
        parser.exit(2,f'Input/output error: {exc}\n')
    for row in results:
        print(f"{row['condition_id']}: {row['status']} {row['reason']}")


if __name__=='__main__':
    main()
