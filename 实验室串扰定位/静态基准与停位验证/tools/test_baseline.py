"""Synthetic fixtures test the software only; they are not lab measurements."""
import copy
import csv
from pathlib import Path
import tempfile
import unittest
from baseline_tools import evaluate, fit_repeat, read_csv, write_csv, fit_files


def fixture(sags=(40,40,40)):
    conditions=[dict(condition_id='S01',L_mm='1000',endpoints_level='yes',
        installation_review='symmetric',reference_method='TEST_ONLY',
        uncertainty_basis='TEST_ONLY',photo_file='TEST_ONLY')]
    rows=[]
    for repeat,sag in enumerate(sags,1):
        for i in range(9):
            rows.append(dict(condition_id='S01',repeat_id=f'R{repeat}',point_index=str(i),
                x_mm=str(i*125),drop_mm=str(4*sag*(i/8)*(1-i/8)),
                reference_uncertainty_mm='1'))
    return conditions,rows


class FitTests(unittest.TestCase):
    def test_exact_parabola(self):
        summary,repeats,points=evaluate(*fixture())
        self.assertEqual(summary[0]['status'],'PASS')
        self.assertAlmostEqual(summary[0]['S_mm'],40)
        self.assertEqual(len(points),27)
        self.assertEqual(len(repeats),3)

    def test_holdout_does_not_fit(self):
        c,r=fixture()
        r[1]['drop_mm']='35'
        result,_,_=evaluate(c,r)
        self.assertAlmostEqual(result[0]['S_mm'],40)
        self.assertIn('HOLDOUT_ERROR',result[0]['reason'])

    def test_blank_is_pending_not_zero(self):
        c,r=fixture()
        r[0]['drop_mm']=''
        result,_,_=evaluate(c,r)
        self.assertEqual(result[0]['status'],'PENDING')
        self.assertEqual(result[0]['model_valid'],'')
        self.assertEqual(result[0]['S_mm'],'')

    def test_three_repeats_required(self):
        result,_,_=evaluate(*fixture((40,40)))
        self.assertEqual(result[0]['status'],'PENDING')

    def test_spread_failure(self):
        result,_,_=evaluate(*fixture((40,40,45)))
        self.assertIn('REPEAT_SPREAD',result[0]['reason'])

    def test_delta_boundary(self):
        c,r=fixture()
        for row in r: row['reference_uncertainty_mm']='2'
        self.assertEqual(evaluate(c,r)[0][0]['status'],'PASS')
        r[0]['reference_uncertainty_mm']='2.01'
        self.assertIn('REFERENCE_TOO_COARSE',evaluate(c,r)[0][0]['reason'])

    def test_holdout_error_boundary(self):
        c,r=fixture()
        r[1]['drop_mm']=str(float(r[1]['drop_mm'])+2)
        self.assertEqual(evaluate(c,r)[0][0]['status'],'PASS')
        r[1]['drop_mm']=str(float(r[1]['drop_mm'])+.001)
        self.assertEqual(evaluate(c,r)[0][0]['status'],'FAIL')

    def test_manual_asymmetry_and_kink(self):
        for state in ('asymmetric','local_kink'):
            c,r=fixture()
            c[0]['installation_review']=state
            self.assertIn('MODEL_NOT_APPLICABLE',evaluate(c,r)[0][0]['reason'])

    def test_unknown_installation_or_evidence(self):
        for field in ('installation_review','endpoints_level','reference_method','uncertainty_basis','photo_file'):
            c,r=fixture()
            c[0][field]=''
            self.assertEqual(evaluate(c,r)[0][0]['status'],'PENDING')

    def test_endpoints_not_level(self):
        c,r=fixture()
        c[0]['endpoints_level']='no'
        self.assertIn('ENDPOINTS_NOT_LEVEL',evaluate(c,r)[0][0]['reason'])

    def test_endpoint_datum(self):
        c,r=fixture()
        r[0]['drop_mm']='5'
        self.assertIn('ENDPOINT_DATUM_ERROR',evaluate(c,r)[0][0]['reason'])

    def test_training_kink(self):
        c,r=fixture()
        r[4]['drop_mm']='60'
        self.assertIn('TRAIN_SHAPE_ERROR',evaluate(c,r)[0][0]['reason'])

    def test_bad_numbers(self):
        for key,val in [('x_mm','nan'),('x_mm','-1'),('x_mm','1001'),
                        ('drop_mm','inf'),('drop_mm','abc'),('reference_uncertainty_mm','0')]:
            c,r=fixture()
            r[2][key]=val
            with self.assertRaises(ValueError): evaluate(c,r)

    def test_duplicate_point(self):
        c,r=fixture()
        r[2]['point_index']='1'
        with self.assertRaises(ValueError): evaluate(c,r)

    def test_incomplete_points(self):
        c,r=fixture()
        r.pop()
        self.assertEqual(evaluate(c,r)[0][0]['status'],'PENDING')

    def test_wrong_position(self):
        c,r=fixture()
        r[1]['x_mm']='190'
        with self.assertRaises(ValueError): evaluate(c,r)

    def test_measured_x_used(self):
        c,r=fixture()
        for row in r:
            i=int(row['point_index'])
            if i not in (0,8):
                x=float(row['x_mm'])+3
                row['x_mm']=str(x)
                row['drop_mm']=str(160*(x/1000)*(1-x/1000))
        self.assertAlmostEqual(evaluate(c,r)[0][0]['S_mm'],40)

    def test_input_not_mutated(self):
        c,r=fixture()
        before=copy.deepcopy((c,r))
        evaluate(c,r)
        self.assertEqual((c,r),before)

    def test_multiple_conditions(self):
        c,r=fixture()
        c2,r2=fixture((60,60,60))
        for row in c2+r2: row['condition_id']='S02'
        result,_,_=evaluate(c+c2,r+r2)
        self.assertEqual([x['S_mm'] for x in result],[40,60])

    def test_file_roundtrip_and_no_overwrite(self):
        c,r=fixture()
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp)
            write_csv(root/'c.csv',list(c[0]),c)
            write_csv(root/'g.csv',list(r[0]),r)
            fit_files(root/'c.csv',root/'g.csv',root/'out')
            output=read_csv(root/'out'/'baseline_results.csv',['model_valid'])
            self.assertEqual(output[0]['model_valid'],'True')
            self.assertTrue((root/'out'/'input_hashes.json').exists())
            with self.assertRaises(FileExistsError): fit_files(root/'c.csv',root/'g.csv',root/'out')

    def test_delivered_templates(self):
        root=Path(__file__).resolve().parents[1]/'测量表'
        c=read_csv(root/'conditions.csv',['condition_id'])
        r=read_csv(root/'geometry.csv',['point_index'])
        self.assertEqual(len(r),27)
        self.assertEqual(evaluate(c,r)[0][0]['status'],'PENDING')
        holds=read_csv(root/'stop_events.csv',['phase'])
        windows=read_csv(root/'steady_windows.csv',['stream'])
        self.assertEqual(len(holds),15)
        self.assertEqual(len(windows),27)
        self.assertTrue(all(not x['height_mm'] for x in holds))
        self.assertTrue(all(not x['start_s'] for x in windows))


if __name__=='__main__':
    unittest.main(verbosity=2)
