"""Offline RTT decoder and crosstalk checks. Python 3, standard library only.

Never opens a COM port, flashes a device, or changes the firmware.
"""
import argparse
import binascii
import csv
import json
import math
from pathlib import Path
import statistics
import struct

MAGIC = bytes.fromhex('D3910150')
FRAME_SIZE = 80
AXES = 'xyz'
STAGES = ('raw', 'world', 'analysis', 'visual')


class Decoder:
    def __init__(self):
        self.buffer = bytearray()
        self.crc_errors = self.discarded_bytes = 0

    def feed(self, data):
        self.buffer.extend(data)
        out = []
        while len(self.buffer) >= 4:
            pos = self.buffer.find(MAGIC[:2])
            if pos < 0:
                count = max(0, len(self.buffer) - 3)
                self.discarded_bytes += count
                del self.buffer[:count]
                break
            self.discarded_bytes += pos
            del self.buffer[:pos]
            if len(self.buffer) < 4:
                break
            version, size = self.buffer[2:4]
            if (version, size) not in ((1, FRAME_SIZE), (2, 92)):
                self.discarded_bytes += 1
                del self.buffer[0]
                continue
            if len(self.buffer) < size:
                break
            frame = self.buffer[:size]
            if binascii.crc_hqx(frame[:-2], 0xffff) != int.from_bytes(frame[-2:], 'big'):
                self.crc_errors += 1
                self.discarded_bytes += 1
                del self.buffer[0]
                continue
            values = struct.unpack('>4I4B6h4f12hH', frame[4:78])
            row = dict(zip(('sequence', 'rtc_ticks', 'rtt_dropped', 'read_errors',
                            'cal_state', 'flags', 'sample_flags', 'wave_sequence'), values[:8]))
            row['sensor_ok'] = int(bool(row['sample_flags'] & 1))
            row['wave_queued'] = int(bool(row['sample_flags'] & 2))
            row['rtc_divider'] = values[-1]
            if not 1 <= row['rtc_divider'] <= 4096:
                raise ValueError('Invalid RTC divider in diagnostic packet.')
            scale = 8192 if version == 2 else 16384
            for i, axis in enumerate(AXES):
                row['raw_' + axis + '_lsb'] = values[8+i]
                row['raw_' + axis + '_g'] = values[8+i] / scale
                row['gyro_' + axis + '_lsb'] = values[11+i]
                row['gyro_' + axis + '_dps'] = values[11+i] / 65.5
            for i, name in enumerate(('qw', 'qx', 'qy', 'qz')):
                row[name] = values[14+i]
            for i, name in enumerate(('roll_deg', 'pitch_deg', 'yaw_deg')):
                row[name] = values[18+i] / 100.0
            for stage_index, stage in enumerate(STAGES[1:]):
                for i, axis in enumerate(AXES):
                    value = values[21+stage_index*3+i]
                    row[stage+'_'+axis+'_lsb'] = value
                    row[stage+'_'+axis+'_g'] = value / scale
            payload = (struct.unpack('>6h', frame[78:90]) if version == 2 else
                       [row[stage+'_'+a+'_lsb'] for stage in ('visual', 'raw') for a in AXES])
            for i, name in enumerate(('visual_x','visual_y','visual_z','raw_x','raw_y','raw_z')):
                row['sent_'+name+'_g'] = payload[i] / scale
            out.append(row)
            del self.buffer[:size]
        return out


def csv_read(path):
    with open(path, encoding='utf-8-sig', newline='') as file:
        return list(csv.DictReader(file))


def csv_write(path, rows, fields=None):
    if not rows and fields is None:
        return
    with open(path, 'w', encoding='utf-8-sig', newline='') as file:
        writer = csv.DictWriter(file, fieldnames=fields or list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def annotate_time(rows):
    previous = None
    session = 0
    elapsed = 0.0
    for row in rows:
        delta = 1 if previous is None else (row['sequence'] - previous['sequence']) & 0xffffffff
        reset = previous is not None and delta > 0x7fffffff
        if reset:
            session += 1
            elapsed = 0.0
        elif previous is not None:
            if row['rtc_divider'] != previous['rtc_divider']:
                raise ValueError('RTC divider changed without a new boot session.')
            elapsed += ((row['rtc_ticks'] - previous['rtc_ticks']) & 0xffffff) * row['rtc_divider'] / 32768.0
        row['session'] = session
        row['time_s'] = elapsed
        row['sequence_gap'] = 0 if previous is None or reset or delta == 0 else delta - 1
        row['duplicate'] = int(previous is not None and delta == 0)
        previous = row
    return rows


def decode_file(path, output):
    decoder = Decoder()
    rows = []
    with open(path, 'rb') as file:
        while True:
            chunk = file.read(65536)
            if not chunk:
                break
            rows.extend(decoder.feed(chunk))
    annotate_time(rows)
    if not rows:
        raise ValueError('No diagnostic frames: check Diagnostic target, RTT channel 1 and logger output.')
    output.mkdir(parents=True, exist_ok=True)
    csv_write(output/'diagnostic.csv', rows)
    summary = dict(frames=len(rows), crc_errors=decoder.crc_errors,
                   discarded_bytes=decoder.discarded_bytes,
                   trailing_bytes=len(decoder.buffer), sessions=1+rows[-1]['session'],
                   sequence_gaps=sum(r['sequence_gap'] for r in rows),
                   invalid_reads=sum(not r['sensor_ok'] for r in rows),
                   clock='RTC = 32768 / recorded divider; 24-bit wrap; time_s relative to first frame per boot')
    (output/'decode_summary.json').write_text(json.dumps(summary, indent=2), encoding='utf-8')
    print(json.dumps(summary, indent=2))
    return rows


def number(row, key):
    value = float(row[key])
    if not math.isfinite(value):
        raise ValueError('Non-finite value in '+key)
    return value


def integer(row, key):
    return int(row[key])


def valid(row):
    return (integer(row, 'sensor_ok') == 1 and integer(row, 'cal_state') == 2
            and integer(row, 'flags') & 3 == 3)


def rms(values, demean=True):
    if not values:
        return 0.0
    mean = statistics.fmean(values) if demean else 0.0
    return math.sqrt(statistics.fmean((v-mean)**2 for v in values))


def column(rows, name):
    return [number(r, name) for r in rows]


def continuity(rows):
    times = column(rows, 'time_s')
    gaps = [b-a for a, b in zip(times, times[1:])]
    return dict(samples=len(rows), duration_s=times[-1]-times[0],
                actual_hz=(len(rows)-1)/(times[-1]-times[0]) if times[-1] > times[0] else 0,
                max_interval_s=max(gaps, default=0),
                lost_attempts=sum(integer(r, 'sequence_gap') for r in rows[1:]),
                duplicates=sum(integer(r, 'duplicate') for r in rows),
                rtt_drop_growth=integer(rows[-1], 'rtt_dropped')-integer(rows[0], 'rtt_dropped'),
                read_error_growth=integer(rows[-1], 'read_errors')-integer(rows[0], 'read_errors'))


def stage_metrics(rows, baseline, primary):
    secondary = 'z' if primary == 'y' else 'y'
    result = []
    for stage in STAGES:
        a = rms(column(rows, stage+'_'+primary+'_g'))
        b = rms(column(rows, stage+'_'+secondary+'_g'))
        noise = rms(column(baseline, stage+'_'+primary+'_g')) if baseline else None
        snr_ok = noise is not None and a >= max(5*noise, 5/16384.0)
        result.append(dict(stage=stage, main_axis=primary, non_excited_axis=secondary,
                           main_ac_rms_g=a, other_ac_rms_g=b,
                           baseline_main_ac_rms_g=noise,
                           main_over_noise=a/max(noise, 1/16384.0) if noise is not None else None,
                           ratio=b/a if a > 0 else None,
                           eligible_snr=snr_ok,
                           main_mean_g=statistics.fmean(column(rows, stage+'_'+primary+'_g')),
                           other_mean_g=statistics.fmean(column(rows, stage+'_'+secondary+'_g'))))
    return result


def analyze(args):
    all_rows = csv_read(args.csv)
    chosen = [r for r in all_rows if integer(r, 'session') == args.session and
              args.start <= number(r, 'time_s') < args.end]
    if len(chosen) < 20:
        raise ValueError('Less than 20 samples in interval. Inspect diagnostic.csv time_s/session first.')
    good = [r for r in chosen if valid(r)]
    if len(good) != len(chosen):
        raise ValueError('Selected interval contains uncalibrated, invalid attitude or failed sensor samples.')
    baseline = [r for r in csv_read(args.baseline) if valid(r)] if args.baseline else []
    if baseline and len({r['session'] for r in baseline}) != 1:
        raise ValueError('Baseline spans multiple boot sessions; use one stationary session.')
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    metrics = stage_metrics(good, baseline, args.axis.lower())
    csv_write(out/'stages.csv', metrics)
    status = continuity(chosen)
    warnings = []
    if status['max_interval_s'] > .020 or any(status[k] for k in ('lost_attempts', 'duplicates', 'rtt_drop_growth', 'read_error_growth')):
        warnings.append('诊断流有缺样、读取失败或时序异常，先修复连续性；不作定量通过结论。')
    if not baseline:
        warnings.append('没有S0静止记录，无法判断主轴信噪比；比值仅供观察。')
    elif continuity(baseline)['max_interval_s'] > .020:
        warnings.append('静止基线有断档；需检查基线后再作信噪比判断。')
    saturation = sum(any(abs(integer(r, 'raw_'+a+'_lsb')) >= 32700 for a in AXES) for r in good)
    if saturation:
        warnings.append('原始加速度接近量程边缘，降低激励后重测，不能通过调小显示增益补救。')
    lines = ['# 单轴串扰检查报告', '', '此报告不是自动故障归因或精度认证。',
             'raw是传感器坐标，world/analysis/visual是算法坐标；须先确认夹具与启动方向对齐。',
             '各级AC RMS均为本级去均值后的值；不同频带只作线索，不能直接比较绝对幅值。', '',
             f'工况：{args.axis.upper()}轴；session={args.session}；窗口={args.start}～{args.end}s。',
             '采样时间以RTT首次收到的有效诊断帧为零点，不是录像/串口启动零点。', '',
             '## 连续性', '```json', json.dumps(status, indent=2), '```',
             f'原始近饱和样本：{saturation}', '',
             '## 各级结果', '|阶段|主轴AC RMS(g)|另一轴AC RMS(g)|另一轴/主轴|主轴超过静止噪声5倍|',
             '|---|---:|---:|---:|---|']
    for m in metrics:
        ratio = '无效' if m['ratio'] is None else f"{100*m['ratio']:.2f}%"
        lines.append(f"|{m['stage']}|{m['main_ac_rms_g']:.6f}|{m['other_ac_rms_g']:.6f}|{ratio}|{'是' if m['eligible_snr'] else '未满足/未提供基线'}|")
    lines += ['', '## 姿态与旋转', '|量|最小|最大|', '|---|---:|---:|']
    for key in ('roll_deg', 'pitch_deg', 'yaw_deg', 'gyro_x_dps', 'gyro_y_dps', 'gyro_z_dps'):
        vals = column(good, key)
        lines.append(f'|{key}|{min(vals):.3f}|{max(vals):.3f}|')
    lines += ['', '## 判读限制'] + ['- '+w for w in warnings]
    decode_summary = Path(args.csv).with_name('decode_summary.json')
    if decode_summary.exists():
        decoded = json.loads(decode_summary.read_text(encoding='utf-8-sig'))
        lines += [f"- 整份RTT文件CRC错误={decoded['crc_errors']}，尾部未成帧字节={decoded['trailing_bytes']}；这不是仅本稳定窗口的计数。"]
    lines += ['- 无论比值大小，都必须人工核对同次参考位移、实际频率、夹具姿态和轴向纯度。',
              '- 10%只是本项目调试目标。原始混轴还可能来自安装、传感器标定或真实机械运动。',
              '- 同一输入重复三次，按实测参考而不是平台设定值比較；稳定窗口不可包含启停。',
              '- 原始合理而world变差：查姿态、坐标和时序；world合理而滤波变差：查滤波与降采样。',
              '- visual已混轴时不要靠关掉动画弱轴修饰；visual合理再检查PC收到值及显示限幅。',
              '- 本工具不从10Hz数据重新计算MCU的Peak/RMS/FFT；这里AC RMS仅用于离线串扰检查。']
    (out/'检查报告.md').write_text('\n'.join(lines)+'\n', encoding='utf-8-sig')
    print(out/'检查报告.md')


def align(args):
    """Exact sequence+payload correspondence, never nearest-time guessing."""
    rows = csv_read(args.diagnostic)
    lookup = {}
    for row in rows:
        if not integer(row, 'wave_queued') or not integer(row, 'sensor_ok'):
            continue
        key = (integer(row, 'wave_sequence'),) + tuple(round(float(row.get('sent_'+stage+'_'+a+'_g', row[stage+'_'+a+'_g'])) * 16384)
                for stage in ('visual', 'raw') for a in AXES)
        lookup.setdefault(key, []).append(row)
    matches = []
    telemetry = csv_read(args.telemetry)
    for wave in telemetry:
        if wave['kind'] != 'wave' or wave['formal'].lower() not in ('1', 'true'):
            continue
        values = tuple(round(number(wave, 'dynamic_'+a+'_g')*16384) for a in AXES)
        values += tuple(round(number(wave, 'a'+a+'_g')*16384) for a in AXES)
        candidates = lookup.get((integer(wave, 'wire_sequence'),)+values, [])
        match = candidates[0] if len(candidates) == 1 else None
        matches.append(dict(pc_time_s=wave['time_s'], pc_wave_sequence=wave['sequence'],
                            wire_sequence=wave['wire_sequence'], match_count=len(candidates),
                            sample_sequence=match['sequence'] if match else '',
                            sample_time_s=match['time_s'] if match else '',
                            session=match['session'] if match else ''))
    if not matches:
        raise ValueError('No formal wave rows in telemetry.csv.')
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    csv_write(out/'wave_alignment.csv', matches)
    summary = dict(pc_wave_frames=len(matches), exact_unique=sum(m['match_count'] == 1 for m in matches),
                   ambiguous=sum(m['match_count'] > 1 for m in matches),
                   unmatched=sum(m['match_count'] == 0 for m in matches))
    report = ['# 接收与显示检查', '', '```json', json.dumps(summary, indent=2), '```',
              '对齐依据是BLE序号与原始/动态6个整数完全一致；重复静止帧的歧义不强行消除。',
              '未匹配可能来自两路录制范围不同、RTT丢帧或不同固件；不能直接认定BLE损坏。',
              '芯片时间与PC接收时间不是同一个时钟，不能相减声称端到端延迟。']
    for key in ('crc_errors', 'wave_loss', 'feature_loss'):
        vals = [integer(r, key) for r in telemetry if r.get(key)]
        if vals:
            report.append(f'- {key}: 首值={vals[0]}，末值={vals[-1]}，增长={vals[-1]-vals[0]}')
    if args.animation:
        animations = csv_read(args.animation)
        ready = [r for r in animations if r['available'].lower() in ('1','true') and r['ready'].lower() in ('1','true')]
        for axis in ('y','z'):
            count = sum(r[axis+'_clipped'].lower() in ('1','true') for r in ready)
            report.append(f'- {axis.upper()} 显示限幅：{count}/{len(ready)}个可用界面刷新点（不是100Hz样本）。')
        settings = {(r['gain_y'],r['gain_z'],r['noise_y_g'],r['noise_z_g'],r['smoothing_y_ms'],r['smoothing_z_ms']) for r in ready}
        report.append('- 本次参数组合数量：'+str(len(settings)))
        report.append('- 参数组合：'+repr(sorted(settings)))
        if len(settings) > 1:
            report.append('- 警告：实验中修改过参数，该记录应分段或重录。')
        good_local = {m['pc_wave_sequence']:m for m in matches if m['match_count'] == 1}
        joined = []
        for row in animations:
            match = good_local.get(row['wave_sequence'])
            if match:
                joined.append(dict(row, mcu_sample_sequence=match['sample_sequence'],
                                   mcu_time_s=match['sample_time_s'], mcu_session=match['session']))
        if joined:
            csv_write(out/'animation_aligned.csv', joined)
    (out/'接收与显示检查.md').write_text('\n'.join(report)+'\n', encoding='utf-8-sig')
    print(json.dumps(summary, indent=2))
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest='command', required=True)
    decode = commands.add_parser('decode')
    decode.add_argument('binary')
    decode.add_argument('--out', required=True)
    check = commands.add_parser('analyze')
    check.add_argument('csv')
    check.add_argument('--axis', choices=('Y','Z'), required=True)
    check.add_argument('--start', type=float, required=True)
    check.add_argument('--end', type=float, required=True)
    check.add_argument('--session', type=int, default=0)
    check.add_argument('--baseline')
    check.add_argument('--out', required=True)
    match = commands.add_parser('align')
    match.add_argument('diagnostic')
    match.add_argument('telemetry')
    match.add_argument('--animation')
    match.add_argument('--out', required=True)
    args = parser.parse_args()
    try:
        if args.command == 'decode':
            decode_file(args.binary, Path(args.out))
        elif args.command == 'analyze':
            if args.end <= args.start:
                raise ValueError('end must exceed start')
            analyze(args)
        else:
            align(args)
    except (ValueError, OSError, KeyError) as ex:
        parser.exit(2, 'ERROR: '+str(ex)+'\n')


if __name__ == '__main__':
    main()
