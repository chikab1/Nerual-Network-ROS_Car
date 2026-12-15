#!/usr/bin/env python3
"""Identify the running controller from its latched topic before recording."""
import json
import os
from pathlib import Path
import uuid

NS = '/blf_three_layer_1027/'
TOPICS = [NS + item for item in (
    'controller_mode status debug motors motors_raw_current pwm pose real_path telemetry_wire '
    'control_trace fault_event timing serial_write_trace calibration imu_feedback '
    'yaw_feedback link_health pwm_ack parameter_updates parameter_descriptions'
).split()] + ['/ghost/pose','/ghost/twist','/ghost/path','/rosout','/rosout_agg']


def main():
    import rospy
    from std_msgs.msg import String
    rospy.init_node('blf_record_check',anonymous=True)
    mode = json.loads(rospy.wait_for_message(NS+'controller_mode',String,timeout=8).data)
    status = json.loads(rospy.wait_for_message(NS+'status',String,timeout=5).data)
    variant = mode.get('variant')
    if variant not in ('A','B') or not mode.get('instance_id') or mode['instance_id']!=status.get('instance_id'):
        raise SystemExit('Missing or inconsistent field identity; check controller and retry.')
    folder = Path.home()/'rosbags'
    folder.mkdir(exist_ok=True)
    prefix = folder / ('blf_'+variant+'_'+uuid.uuid4().hex[:8])
    print('Recording',mode['version'],len(TOPICS),'topics:',prefix,flush=True)
    rospy.signal_shutdown('begin recording')
    os.execvp('rosbag',['rosbag','record','--buffsize=256','--chunksize=1024',
                        '--min-space=1G','--tcpnodelay','-o',str(prefix)]+TOPICS)


if __name__=='__main__':
    main()
