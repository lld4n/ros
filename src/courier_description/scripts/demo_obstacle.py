#!/usr/bin/env python3
"""Add, reposition or remove a cylindrical obstacle in the warehouse world."""
import argparse
import json
import math
import subprocess

NAME = 'courier_demo_obstacle'
HEIGHT = 0.8


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--world', default='warehouse')
    commands = parser.add_subparsers(dest='command', required=True)
    for command in ('spawn', 'move'):
        action = commands.add_parser(command)
        action.add_argument('x', type=float, help='Gazebo world X in metres')
        action.add_argument('y', type=float, help='Gazebo world Y in metres')
        if command == 'spawn':
            action.add_argument('--radius', type=float, default=0.25)
    commands.add_parser('remove')
    args = parser.parse_args()
    if args.command == 'spawn':
        if not math.isfinite(args.radius) or args.radius <= 0:
            parser.error('--radius must be finite and positive')
        geometry = (f'<geometry><cylinder><radius>{args.radius}</radius>'
                    f'<length>{HEIGHT}</length></cylinder></geometry>')
        sdf = (f'<sdf version="1.9"><model name="{NAME}"><static>true</static>'
               f'<link name="body"><collision name="collision">{geometry}</collision>'
               f'<visual name="visual">{geometry}<material><ambient>1 0.1 0.1 1</ambient>'
               '<diffuse>1 0.1 0.1 1</diffuse></material></visual></link></model></sdf>')
        service, message = 'create', 'EntityFactory'
        request = f'name: "{NAME}" sdf: {json.dumps(sdf)} pose {{ '
    elif args.command == 'move':
        service, message = 'set_pose', 'Pose'
        request = f'name: "{NAME}" '
    else:
        service, message = 'remove', 'Entity'
        request = f'name: "{NAME}" type: MODEL'
    if args.command in ('spawn', 'move'):
        if not all(map(math.isfinite, (args.x, args.y))):
            parser.error('coordinates must be finite')
        request += f'position {{ x: {args.x} y: {args.y} z: {HEIGHT / 2} }} orientation {{ w: 1 }}'
        if args.command == 'spawn':
            request += ' }'
    try:
        result = subprocess.run([
            'gz', 'service', '-s', f'/world/{args.world}/{service}',
            '--reqtype', f'gz.msgs.{message}', '--reptype', 'gz.msgs.Boolean',
            '--timeout', '3000', '--req', request,
        ], capture_output=True, text=True, timeout=8)
    except (OSError, subprocess.TimeoutExpired) as exc:
        parser.exit(1, f'{exc}\n')
    if result.returncode or 'data: true' not in result.stdout:
        parser.exit(1, f'Gazebo {service} failed: {result.stdout} {result.stderr}\n')
    print(f'{args.command}: {NAME}')


if __name__ == '__main__':
    main()
