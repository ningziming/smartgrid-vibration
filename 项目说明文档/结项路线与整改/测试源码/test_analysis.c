#include <assert.h>
#include <stdio.h>
#include <math.h>
#include "dynamic.h"
#include "attitude.h"
#include "spectrum.h"
#include "telemetry.h"
int main(void)
{
    int i;int16_t a[3]={0,0,8192},g[3]={0,0,0},v[3];uint8_t h[20];uint32_t seq;
    dynamic_init();spectrum_init();
    for(i=0;i<3500;i++)dynamic_process_sample(a,g,v);
    assert(g_cal_state==ACC_CAL_FINISHED && g_attitude_valid);
    assert(!g_feature_valid);
    for(i=0;i<100;i++)dynamic_process_sample(a,g,v);
    assert(g_feature_valid);
    puts("PASS no_features_before_calibration_and_complete_window");
    dynamic_invalidate_window();seq=g_fft_sequence;
    assert(!g_feature_valid && !g_fft_valid && g_feature_count==0);
    for(i=0;i<255;i++)
    {
        v[0]=(int16_t)(1000*sin(2*3.141592653589793*2*i/100));v[1]=v[2]=0;
        spectrum_feed_sample(v);spectrum_process_if_ready(1);
    }
    assert(g_fft_sequence==seq);spectrum_feed_sample(v);spectrum_process_if_ready(1);
    assert(g_fft_sequence==seq+1 && g_fft_valid);
    puts("PASS gap_discards_partial_fft_then_requires_256_new_samples");
    dynamic_invalidate_window();assert(!g_fft_axis_valid[0] && g_fft_main_frequency_hz==0);
    puts("PASS invalidation_clears_published_features");
    telemetry_build_health(255,1,0,3,2,9,2000,7,0,h);
    assert(h[2]==2 && h[3]==3 && h[4]==255 && h[5]==12 && h[8]==0 && h[9]==3);
    assert(h[14]==7 && h[15]==208);
    assert((((uint16_t)h[18]<<8)|h[19])==telemetry_crc16_ccitt(h,18));
    puts("PASS health_encoder_crc_layout");
    {
        waveform_average_t avg;
        int16_t raw[3] = {0,0,-32000}, vis[3] = {0,400,0}, raw_out[3], vis_out[3];
        waveform_average_reset(&avg);
        for (i=0; i<10; i++) {
            raw[0] = (int16_t)(i == 9 ? 30000 : 0);
            assert(waveform_average_add(&avg, raw, vis, raw_out, vis_out) == (i==9));
        }
        assert(raw_out[0]==3000 && raw_out[2]==-32000 && vis_out[1]==400);
        waveform_average_add(&avg, raw, vis, raw_out, vis_out);
        waveform_average_reset(&avg);
        assert(avg.count==0 && avg.raw_sum[0]==0);
        puts("PASS ten_sample_block_mean_and_gap_reset");
    }
    {
        float reference = g_acc_gravity_reference_raw;
        dynamic_invalidate_window();
        attitude_handle_clipping(g, false);
        assert(g_attitude_valid && g_cal_state==ACC_CAL_FINISHED && !g_feature_valid);
        for (i=0; i<100; i++) dynamic_process_sample(a,g,v);
        assert(g_feature_valid);
        dynamic_invalidate_window();
        attitude_handle_clipping(g, true);
        assert(!g_attitude_valid && !g_feature_valid);
        a[2] = 16000;
        for (i=0; i<12; i++) dynamic_process_sample(a,g,v);
        assert(!g_attitude_valid);
        a[2] = 8192;
        for (i=0; i<9; i++) dynamic_process_sample(a,g,v);
        assert(!g_attitude_valid);
        dynamic_process_sample(a,g,v);
        assert(g_attitude_valid && g_cal_state==ACC_CAL_FINISHED && !g_feature_valid);
        for (i=0; i<99; i++) dynamic_process_sample(a,g,v);
        assert(g_feature_valid && g_acc_gravity_reference_raw==reference);
        puts("PASS clipping_retains_baseline_and_requires_clean_recovery");
    }
    {
        int16_t no_accel[3] = {0,0,0}, rotation[3] = {6550,0,0};
        float last_roll, initial_q1 = g_attitude_q[1];
        attitude_update_display_angles();
        last_roll = g_roll_deg;
        for (i=0; i<25; i++) attitude_process_sample(no_accel, rotation, ACC_CAL_FINISHED);
        assert(g_attitude_valid && g_attitude_q[1] > initial_q1 + 0.1f);
        assert(g_roll_deg == last_roll);
        attitude_update_display_angles();
        assert(fabs(g_roll_deg - 25.0f) < 1.0f && fabs(g_pitch_deg) < 1.0f);
        puts("PASS quaternion_tracks_each_sample_and_roll_is_computed_on_request");
    }
    printf("HEALTH_GOLDEN=");for(i=0;i<20;i++)printf("%02X",h[i]);puts("");
    return 0;
}
