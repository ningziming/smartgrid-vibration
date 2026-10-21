#include <assert.h>
#include <stdio.h>
#include <math.h>
#include "dynamic.h"
#include "attitude.h"
#include "spectrum.h"
#include "telemetry.h"
int main(void)
{
    int i;int16_t a[3]={0,0,16384},g[3]={0,0,0},v[3];uint8_t h[20];uint32_t seq;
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
    assert(h[3]==3 && h[4]==255 && h[5]==12 && h[8]==0 && h[9]==3);
    assert(h[14]==7 && h[15]==208);
    assert((((uint16_t)h[18]<<8)|h[19])==telemetry_crc16_ccitt(h,18));
    puts("PASS health_encoder_crc_layout");
    printf("HEALTH_GOLDEN=");for(i=0;i<20;i++)printf("%02X",h[i]);puts("");
    return 0;
}
