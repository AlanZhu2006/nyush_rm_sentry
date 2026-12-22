"""Zero-compression loopback gateway enforcing the 4-topic write boundary."""

from __future__ import annotations

import argparse
import asyncio
import json
import signal
import socket
import struct
import sys

from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
import rclpy
from rclpy.serialization import deserialize_message
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String
from websockets.asyncio.client import connect
from websockets.asyncio.server import serve
from websockets.exceptions import ConnectionClosed, InvalidHandshake


PROTOCOLS = ['foxglove.sdk.v1', 'foxglove.websocket.v1']
OPERATOR_SCHEMAS = {
    '/sentry/operator/command': ('std_msgs/msg/String', String),
    '/sentry/operator/drive': ('std_msgs/msg/String', String),
    '/sentry/operator/goal': ('geometry_msgs/msg/PoseStamped', PoseStamped),
    '/sentry/operator/initialpose': ('geometry_msgs/msg/PoseWithCovarianceStamped', PoseWithCovarianceStamped),
}
VIEW_OPERATIONS = {
    'subscribe',
    'unsubscribe',
    'subscribeConnectionGraph',
    'unsubscribeConnectionGraph',
    'fetchAsset',
}
WRITE_LIMIT = 4 * 1024 * 1024  # 4 MiB prevents 32 KiB pause stalls on 625 KB PointCloud2 frames
MAX_FRAME_BYTES = 24 * 1024 * 1024


def _set_nodelay(ws) -> None:
    transport = getattr(ws, 'transport', None)
    sock = transport.get_extra_info('socket') if transport is not None else None
    if sock is not None:
        try:
            sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        except OSError:
            pass


class PublishPolicy:
    def __init__(self, publishers):
        self.publishers = publishers
        self.channels = {}
        self._warned_unknown = set()

    def filter(self, frame):
        """Return (upstream_frame, client_error_frame)."""
        if isinstance(frame, bytes):
            if 5 < len(frame) <= 4096 and frame[0] == 1:
                channel, = struct.unpack_from('<I', frame, 1)
                topic = self.channels.get(channel)
                if topic is not None:
                    try:
                        message = deserialize_message(frame[5:], OPERATOR_SCHEMAS[topic][1])
                    except (RuntimeError, ValueError, TypeError):
                        return None, None
                    self.publishers[topic].publish(message)
                    return None, None
                if channel not in self._warned_unknown:
                    self._warned_unknown.add(channel)
                    print(f'ws_filter: dropped publish on unadvertised channel {channel}', file=sys.stderr, flush=True)
                    return None, json.dumps({
                        'op': 'status',
                        'level': 1,
                        'message': f'Channel {channel} is not advertised on this session; reconnect or reload panel',
                    })
            return None, None

        try:
            message = json.loads(frame)
        except (ValueError, RecursionError):
            return None, None
        if not isinstance(message, dict) or not isinstance(message.get('op'), str):
            return None, None
        op = message['op']
        if op in VIEW_OPERATIONS:
            return frame, None
        if op == 'advertise' and isinstance(message.get('channels'), list):
            rejected = []
            for channel in message['channels']:
                if not isinstance(channel, dict) or len(self.channels) >= 24:
                    continue
                channel_id = channel.get('id')
                topic = channel.get('topic')
                if not isinstance(topic, str) or topic not in OPERATOR_SCHEMAS:
                    rejected.append(str(topic))
                    continue
                schema, _ = OPERATOR_SCHEMAS[topic]
                if (channel.get('schemaName') in (schema, schema.replace('/msg/', '/'))
                        and channel.get('encoding') == 'cdr' and type(channel_id) is int
                        and 0 <= channel_id < 2**32
                        and self.channels.get(channel_id, topic) == topic):
                    self.channels[channel_id] = topic
                    self._warned_unknown.discard(channel_id)
                else:
                    rejected.append(str(topic))
            if rejected:
                err = json.dumps({
                    'op': 'status',
                    'level': 2,
                    'message': f'Client publish rejected for non-whitelisted topic(s): {", ".join(rejected)}',
                })
                return None, err
        if op == 'unadvertise' and isinstance(message.get('channelIds'), list):
            for channel_id in message['channelIds']:
                if type(channel_id) is int:
                    self.channels.pop(channel_id, None)
                    self._warned_unknown.discard(channel_id)
        return None, None


def server_frame(frame):
    if isinstance(frame, str) and '"serverInfo"' in frame:
        try:
            message = json.loads(frame)
        except (ValueError, RecursionError):
            return frame
        if isinstance(message, dict) and message.get('op') == 'serverInfo':
            capabilities = message.get('capabilities', [])
            message['capabilities'] = sorted(set(capabilities) | {'clientPublish'})
            message['supportedEncodings'] = ['cdr']
            return json.dumps(message)
    return frame


async def forward_client(client, bridge, policy):
    try:
        async for frame in client:
            upstream, client_err = policy.filter(frame)
            if upstream is not None:
                await bridge.send(upstream)
            if client_err is not None:
                await client.send(client_err)
    except ConnectionClosed:
        pass


async def forward_bridge(bridge, client):
    try:
        async for frame in bridge:
            out = server_frame(frame)
            if out is not None:
                await client.send(out)
    except ConnectionClosed:
        pass


async def run(port, upstream_port, publishers):
    stopped = asyncio.Event()
    loop = asyncio.get_running_loop()
    for sig in (signal.SIGINT, signal.SIGTERM):
        loop.add_signal_handler(sig, stopped.set)

    async def handle(client):
        _set_nodelay(client)
        try:
            async with connect(
                f'ws://127.0.0.1:{upstream_port}',
                subprotocols=[client.subprotocol],
                compression=None,
                max_size=MAX_FRAME_BYTES,
                write_limit=WRITE_LIMIT,
                max_queue=32,
                ping_interval=10,
                ping_timeout=10,
                open_timeout=4,
                proxy=None,
            ) as bridge:
                _set_nodelay(bridge)
                policy = PublishPolicy(publishers)
                tasks = [
                    asyncio.create_task(forward_client(client, bridge, policy)),
                    asyncio.create_task(forward_bridge(bridge, client)),
                ]
                try:
                    await asyncio.wait(tasks, return_when=asyncio.FIRST_COMPLETED)
                finally:
                    for task in tasks:
                        task.cancel()
                    await asyncio.gather(*tasks, return_exceptions=True)
        except (OSError, TimeoutError, InvalidHandshake):
            await client.close(1013, 'Foxglove Bridge is starting')

    async with serve(
        handle,
        '127.0.0.1',
        port,
        subprotocols=PROTOCOLS,
        compression=None,
        max_size=16384,
        write_limit=WRITE_LIMIT,
        max_queue=32,
        ping_interval=10,
        ping_timeout=10,
    ):
        print(f'Foxglove operator gateway (zero-compression) listening at ws://127.0.0.1:{port}', flush=True)
        await stopped.wait()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--port', type=int, default=8766)
    parser.add_argument('--upstream-port', type=int, default=18766)
    args = parser.parse_args()
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('sentry_foxglove_gateway', enable_rosout=False, start_parameter_services=False)
    publishers = {topic: node.create_publisher(kind, topic, 20 if topic.endswith('/command') else 1)
                  for topic, (_, kind) in OPERATOR_SCHEMAS.items()}
    try:
        asyncio.run(run(args.port, args.upstream_port, publishers))
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
