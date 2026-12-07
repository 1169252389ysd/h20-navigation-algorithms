#!/usr/bin/env python3
"""Create a local DDS configuration; no ROS nodes or robot requests."""
import argparse
from pathlib import Path
import socket
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]

def main():
    p = argparse.ArgumentParser()
    p.add_argument('--interface', required=True, help='Wired interface connected to the B2W network')
    p.add_argument('--peer', action='append', default=[], help='Additional DDS peer, e.g. operator IP')
    a = p.parse_args()
    if a.interface not in dict((name, idx) for idx, name in socket.if_nameindex()):
        p.error('Interface does not exist on this computer')
    root = ET.Element('CycloneDDS'); domain = ET.SubElement(root, 'Domain', Id='any')
    general = ET.SubElement(domain, 'General')
    ET.SubElement(ET.SubElement(general, 'Interfaces'), 'NetworkInterface', name=a.interface)
    ET.SubElement(general, 'AllowMulticast').text = 'spdp'
    ET.SubElement(general, 'DontRoute').text = 'true'
    discovery = ET.SubElement(domain, 'Discovery')
    peers = ET.SubElement(discovery, 'Peers')
    for address in ['127.0.0.1'] + a.peer:
        ET.SubElement(peers, 'Peer', Address=address)
    ET.SubElement(discovery, 'ParticipantIndex').text = 'auto'
    ET.SubElement(discovery, 'MaxAutoParticipantIndex').text = '120'
    ET.SubElement(ET.SubElement(domain, 'Internal'), 'SocketReceiveBufferSize', min='4MiB', max='4MiB')
    path = ROOT / 'config/cyclonedds_robot.xml'
    ET.indent(root)
    ET.ElementTree(root).write(path, encoding='utf-8', xml_declaration=True)
    print(path)

if __name__ == '__main__':
    main()
