"""Truth-process-only transport setup, before ROS init; builtin is full rollback.

A real truth odometry publish blocked the raw TAP fanout loop for 331 ms.
Use the already verified loopback profile to avoid SHM and use asynchronous sending.
Finite runtime checks cannot guarantee all future publication calls are bounded.
"""
import os
from sensor_transport import configure_sensor_transport,inspect_sensor_transport


def configure_truth_transport():
    mode=os.environ.get('STAGE12_TRUTH_TRANSPORT','udp_loopback')
    if mode not in ('builtin','udp_loopback'):
        raise ValueError('STAGE12_TRUTH_TRANSPORT must be udp_loopback or builtin')
    if mode=='builtin':return dict(mode=mode,profile_path=None,publication_mode=os.environ.get('RMW_FASTRTPS_PUBLICATION_MODE'))
    publication=os.environ.get('STAGE12_TRUTH_PUBLICATION_MODE','ASYNCHRONOUS')
    if publication not in ('ASYNCHRONOUS','SYNCHRONOUS','AUTO'):
        raise ValueError('invalid STAGE12_TRUTH_PUBLICATION_MODE: '+publication)
    configured=configure_sensor_transport(mode=mode)
    os.environ['RMW_FASTRTPS_PUBLICATION_MODE']=publication
    return dict(configured,publication_mode=publication)


def inspect_truth_transport():
    return dict(inspect_sensor_transport(mode=os.environ.get('STAGE12_TRUTH_TRANSPORT','udp_loopback')),
                publication_mode=os.environ.get('RMW_FASTRTPS_PUBLICATION_MODE'))
