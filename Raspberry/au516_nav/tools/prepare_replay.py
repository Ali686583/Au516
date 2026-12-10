#!/usr/bin/env python3
"""Créer un bag de perception sans /map ni corrections map->odom historiques.

À exécuter sous ROS 2 Jazzy. Ne lance ni pont matériel ni lecture du bag.
"""
import argparse
from pathlib import Path
import yaml


def main():
    import rosbag2_py
    from rclpy.serialization import deserialize_message, serialize_message
    from tf2_msgs.msg import TFMessage

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source')
    parser.add_argument('destination')
    args = parser.parse_args()
    source, destination = Path(args.source), Path(args.destination)
    if destination.exists():
        parser.error('Le dossier destination doit être nouveau')
    metadata = yaml.safe_load((source / 'metadata.yaml').read_text())
    storage_id = metadata['rosbag2_bagfile_information']['storage_identifier']
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(source), storage_id=storage_id),
                rosbag2_py.ConverterOptions('', ''))
    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=str(destination), storage_id='sqlite3'),
                rosbag2_py.ConverterOptions('', ''))
    keep = {'/scan', '/odom', '/tf', '/tf_static'}
    for topic in reader.get_all_topics_and_types():
        if topic.name in keep:
            writer.create_topic(topic)
    counts = dict.fromkeys(keep, 0)
    while reader.has_next():
        topic, data, stamp = reader.read_next()
        if topic not in keep:
            continue
        if topic in ('/tf', '/tf_static'):
            msg = deserialize_message(data, TFMessage)
            edges = {('odom', 'base_link')} if topic == '/tf' else {('base_link', 'laser')}
            msg.transforms = [t for t in msg.transforms
                              if (t.header.frame_id.lstrip('/'), t.child_frame_id.lstrip('/')) in edges]
            if not msg.transforms:
                continue
            data = serialize_message(msg)
        writer.write(topic, data, stamp)
        counts[topic] += 1
    del writer
    print(counts)
    if not all(counts.values()):
        raise RuntimeError('Bag incomplet : vérifier scan, odom et les deux TF avant rejeu')


if __name__ == '__main__':
    main()
