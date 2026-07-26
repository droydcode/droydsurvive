/* vive_stream — minimal JSONL pose streamer for the UMI rig.
 *
 * Prints one line per tracker pose update:
 *   {"obj":"T21","t":<host CLOCK_MONOTONIC s>,"p":[x,y,z],"q":[w,x,y,z]}
 * libsurvive's run-time base is CLOCK_MONOTONIC, so a single paired sample at
 * startup maps pose times onto the host clock exactly (same clock family the
 * UMI server stamps frames/IMU with).
 *
 * Build: gcc vive_stream.c -o vive_stream -I include -I build/include \
 *          -L build -lsurvive -Wl,-rpath,$PWD/build
 * Run:   ./vive_stream --lighthouse-gen 2
 * Exits nonzero on driver death — callers wrap it in a restart loop.
 */
#include <libsurvive/survive_api.h>
#include <stdio.h>
#include <time.h>

int main(int argc, char **argv) {
    SurviveSimpleContext *actx = survive_simple_init(argc, argv);
    if (!actx)
        return 2;
    survive_simple_start_thread(actx);

    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    double host0 = ts.tv_sec + ts.tv_nsec * 1e-9;
    double run0 = survive_simple_run_time(actx);
    double offset = host0 - run0;

    struct SurviveSimpleEvent event = {0};
    while (survive_simple_wait_for_event(actx, &event) != SurviveSimpleEventType_Shutdown) {
        if (event.event_type != SurviveSimpleEventType_PoseUpdateEvent)
            continue;
        const struct SurviveSimplePoseUpdatedEvent *pe = survive_simple_get_pose_updated_event(&event);
        if (!pe || survive_simple_object_get_type(pe->object) != SurviveSimpleObject_OBJECT)
            continue;   /* trackers only — skip lighthouses/external */
        SurvivePose pose;
        FLT t = survive_simple_object_get_latest_pose(pe->object, &pose);
        printf("{\"obj\":\"%s\",\"t\":%.6f,\"p\":[%.6f,%.6f,%.6f],\"q\":[%.7f,%.7f,%.7f,%.7f]}\n",
               survive_simple_object_name(pe->object), t + offset,
               pose.Pos[0], pose.Pos[1], pose.Pos[2],
               pose.Rot[0], pose.Rot[1], pose.Rot[2], pose.Rot[3]);
        fflush(stdout);
    }
    survive_simple_close(actx);
    return 0;
}
