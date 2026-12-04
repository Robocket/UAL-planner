#!/usr/bin/env python3
"""Enable read-only thrust telemetry in the local PX4 v1.16 DDS build."""
import argparse
from pathlib import Path


def configure(source):
    path = Path(source)/'src/modules/uxrce_dds_client/dds_topics.yaml'
    text = path.read_text()
    output_topic = '/fmu/out/vehicle_thrust_setpoint'
    if f'topic: {output_topic}\n' in text:
        return False
    marker = 'publications:\n'
    if text.count(marker) != 1:
        raise ValueError('Expected one DDS publications section')
    entry = f'\n  - topic: {output_topic}\n    type: px4_msgs::msg::VehicleThrustSetpoint\n'
    path.write_text(text.replace(marker, marker+entry, 1))
    return True


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source', type=Path)
    args = parser.parse_args()
    print('DDS thrust output enabled; rebuild PX4' if configure(args.source) else 'DDS thrust output already enabled')
