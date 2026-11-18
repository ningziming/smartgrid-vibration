import argparse
import binascii
import csv
import math
from pathlib import Path
import struct
import tempfile
import unittest

import diagnostic_tools as d


def frame(seq=0, tick=0, ok=True, values=None):
    payload = struct.pack('>4I4B6h4f12hH', seq, tick, 0, 0, 2, 3,
                          3 if ok else 0, seq & 255,
                          100, -200, 16384, 10, -20, 30,
                          1.0, 0.0, 0.0, 0.0,
                          123, -234, 345, *(values or list(range(-4, 5))), 2)
    packet = d.MAGIC + payload
    return packet + struct.pack('>H', binascii.crc_hqx(packet, 0xffff))


class DiagnosticTests(unittest.TestCase):
    def test_layout_units_and_signed(self):
        row = d.Decoder().feed(frame())[0]
        self.assertEqual(row['raw_y_lsb'], -200)
        self.assertEqual(row['raw_z_g'], 1)
        self.assertEqual(row['world_x_lsb'], -4)
        self.assertEqual(row['analysis_y_lsb'], 0)
        self.assertEqual(row['visual_z_lsb'], 4)
        self.assertAlmostEqual(row['gyro_z_dps'], 30/65.5)
        self.assertEqual(row['pitch_deg'], -2.34)

    def test_v2_keeps_full_rate_and_averaged_wave_separate(self):
        payload = frame()[4:-2]
        packet = bytes.fromhex('D391025C') + payload + struct.pack('>6h', -24576, 0, 0, 8192, 0, 0)
        packet += struct.pack('>H', binascii.crc_hqx(packet, 0xffff))
        old, new = d.Decoder().feed(frame() + packet)
        self.assertEqual(old['raw_z_g'], 1)
        self.assertEqual(new['raw_z_g'], 2)
        self.assertEqual(new['sent_visual_x_g'], -3)
        self.assertEqual(new['sent_raw_x_g'], 1)

    def test_fragmentation_every_byte(self):
        decoder = d.Decoder()
        rows = []
        for byte in frame():
            rows += decoder.feed(bytes([byte]))
        self.assertEqual(len(rows), 1)
        self.assertEqual(decoder.crc_errors, 0)

    def test_truncated_waits(self):
        decoder = d.Decoder()
        self.assertEqual(decoder.feed(frame()[:40]), [])
        self.assertEqual(len(decoder.feed(frame()[40:])), 1)

    def test_crc_and_resync(self):
        bad = bytearray(frame())
        bad[40] ^= 0x10
        decoder = d.Decoder()
        rows = decoder.feed(b'Logger header\n'+bad+b'junk'+frame(9))
        self.assertEqual([r['sequence'] for r in rows], [9])
        self.assertEqual(decoder.crc_errors, 1)

    def test_random_offset_and_multiple_frames(self):
        rows = d.Decoder().feed(frame()[17:] + frame(5) + frame(6))
        self.assertEqual([r['sequence'] for r in rows], [5, 6])

    def test_rtc_and_sequence_wrap(self):
        rows = d.annotate_time(d.Decoder().feed(frame(0xffffffff, 0xffff00)+frame(0, 72)))
        self.assertEqual(rows[1]['session'], 0)
        self.assertEqual(rows[1]['sequence_gap'], 0)
        self.assertAlmostEqual(rows[1]['time_s'], 328/16384)

    def test_reset_is_new_session(self):
        rows = d.annotate_time(d.Decoder().feed(frame(900, 99900)+frame(0, 0)))
        self.assertEqual(rows[1]['session'], 1)
        self.assertEqual(rows[1]['time_s'], 0)

    def test_gap_and_duplicate(self):
        rows = d.annotate_time(d.Decoder().feed(frame(5)+frame(8,984)+frame(8,984)))
        self.assertEqual(rows[1]['sequence_gap'], 2)
        self.assertEqual(rows[2]['duplicate'], 1)

    def test_invalid_sensor_excluded(self):
        self.assertFalse(d.valid(d.Decoder().feed(frame(ok=False))[0]))

    def test_crc_reference(self):
        self.assertEqual(binascii.crc_hqx(b'123456789', 0xffff), 0x29b1)

    def test_ratio_is_same_stage(self):
        baseline = []
        rows = []
        for i in range(100):
            row, quiet = {}, {}
            for stage in d.STAGES:
                row[stage+'_y_g'] = .04*math.sin(i*2*math.pi/100)
                row[stage+'_z_g'] = .002*math.sin(i*2*math.pi/100) + (1 if stage == 'raw' else 0)
                quiet[stage+'_y_g'] = .0001*math.sin(i)
                quiet[stage+'_z_g'] = .0001*math.cos(i)
            rows.append(row)
            baseline.append(quiet)
        for metric in d.stage_metrics(rows, baseline, 'y'):
            self.assertAlmostEqual(metric['ratio'], .05)
            self.assertTrue(metric['eligible_snr'])

    def test_no_baseline_never_qualified(self):
        row = {stage+'_'+a+'_g': .0 for stage in d.STAGES for a in d.AXES}
        for metric in d.stage_metrics([row], [], 'y'):
            self.assertFalse(metric['eligible_snr'])
            self.assertIsNone(metric['ratio'])

    def test_decode_file_preserves_end(self):
        with tempfile.TemporaryDirectory() as directory:
            base = Path(directory)
            (base/'input.bin').write_bytes(frame()+frame(1,328)+frame(2,656)[:30])
            rows = d.decode_file(base/'input.bin', base/'decoded')
            self.assertEqual(len(rows), 2)
            self.assertEqual(len(d.csv_read(base/'decoded'/'diagnostic.csv')), 2)

    def test_alignment_ambiguity_not_guessed(self):
        with tempfile.TemporaryDirectory() as directory:
            base = Path(directory)
            rows = d.annotate_time(d.Decoder().feed(frame(1,328)+frame(257,328*257)))
            d.csv_write(base/'diag.csv', rows)
            row = rows[0]
            wave = dict(kind='wave', formal=1, sequence=10, wire_sequence=1, time_s=1.0)
            for a in d.AXES:
                wave['dynamic_'+a+'_g'] = row['visual_'+a+'_g']
                wave['a'+a+'_g'] = row['raw_'+a+'_g']
            d.csv_write(base/'telemetry.csv', [wave])
            args = argparse.Namespace(diagnostic=base/'diag.csv', telemetry=base/'telemetry.csv', animation=None, out=base/'out')
            result = d.align(args)
            self.assertEqual(result['ambiguous'], 1)
            self.assertEqual(result['exact_unique'], 0)

    def test_analysis_invalid_interval_rejected(self):
        with tempfile.TemporaryDirectory() as directory:
            base = Path(directory)
            rows = d.annotate_time(d.Decoder().feed(b''.join(frame(i,i*328,ok=i!=10) for i in range(30))))
            d.csv_write(base/'diag.csv', rows)
            args = argparse.Namespace(csv=base/'diag.csv', axis='Y', start=0, end=1, session=0, baseline=None, out=base/'out')
            with self.assertRaisesRegex(ValueError, 'invalid'):
                d.analyze(args)

    def test_report_success_is_not_experimental_pass(self):
        with tempfile.TemporaryDirectory() as directory:
            base = Path(directory)
            rows = d.annotate_time(d.Decoder().feed(b''.join(frame(i,i*164) for i in range(100))))
            d.csv_write(base/'diag.csv', rows)
            args = argparse.Namespace(csv=base/'diag.csv', axis='Y', start=0, end=1, session=0, baseline=None, out=base/'out')
            d.analyze(args)
            self.assertTrue((base/'out'/'stages.csv').exists())
            text = (base/'out'/'检查报告.md').read_text(encoding='utf-8-sig')
            self.assertIn('没有S0静止记录', text)
            self.assertIn('不是自动故障归因', text)

    def test_exact_alignment_and_animation_join(self):
        with tempfile.TemporaryDirectory() as directory:
            base = Path(directory)
            rows = d.annotate_time(d.Decoder().feed(frame(9,164)))
            d.csv_write(base/'diag.csv', rows)
            row = rows[0]
            wave = dict(kind='wave',formal='1', sequence='42', wire_sequence='9', time_s='8',
                        crc_errors='0',wave_loss='0',feature_loss='0')
            for a in d.AXES:
                wave['dynamic_'+a+'_g'] = row['visual_'+a+'_g']
                wave['a'+a+'_g'] = row['raw_'+a+'_g']
            d.csv_write(base/'telemetry.csv',[wave])
            animation = dict(time_s='8.02',wave_sequence='42',available='1',ready='1',y_clipped='1',z_clipped='0',
                             gain_y='.20',gain_z='.20',noise_y_g='.003',noise_z_g='.003',smoothing_y_ms='60',smoothing_z_ms='60')
            d.csv_write(base/'animation.csv',[animation])
            args = argparse.Namespace(diagnostic=base/'diag.csv',telemetry=base/'telemetry.csv',animation=base/'animation.csv',out=base/'out')
            result = d.align(args)
            self.assertEqual(result['exact_unique'],1)
            self.assertEqual(d.csv_read(base/'out'/'animation_aligned.csv')[0]['mcu_sample_sequence'],'9')

    def test_template_columns_and_fixed_profile(self):
        template = Path(__file__).resolve().parent.parent/'04_记录表.csv'
        with template.open(encoding='utf-8-sig',newline='') as file:
            rows = list(csv.reader(file))
        for row in rows[1:]:
            self.assertEqual(len(row),len(rows[0]))
        for row in d.csv_read(template):
            self.assertEqual(row['Y增益'],'0.20')
            self.assertEqual(row['Z增益'],'0.20')
            self.assertEqual(row['Y平滑ms'],'60')
            self.assertEqual(row['Z平滑ms'],'60')


if __name__ == '__main__':
    unittest.main(verbosity=2)
