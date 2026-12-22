#!/usr/bin/env python3
"""Validate and call the active ROS map writer without a ROS CLI daemon."""

import os
import sys
import time

import rclpy
from rcl_interfaces.msg import ParameterType
from rcl_interfaces.srv import GetParameters
from std_srvs.srv import Trigger


DISCOVERY_SECONDS = 5.0
DUAL_PREFERENCE_SECONDS = 0.5
PARAMETER_SECONDS = 5.0
SAVE_TIMEOUT_SECONDS = 60.0


class MapSaveError(RuntimeError):
    pass


class PrimaryPcdDisabled(MapSaveError):
    pass


def canonical_output(path):
    parent, name = os.path.split(path)
    if not os.path.isabs(path) or name in {'', '.', '..'}:
        raise MapSaveError(f'Map output must be an absolute file path: {path!r}')
    # Resolve directories so equivalent workspace paths match, preserving the
    # destination's name even if the file itself currently is a symlink.
    return os.path.join(os.path.realpath(parent), name)


def choose_writer(node, dual, primary, deadline):
    primary_ready_at = None
    while True:
        if dual.service_is_ready():
            return 'dual', '/dual_mid360_map', dual
        now = time.monotonic()
        available_until = deadline
        if primary.service_is_ready():
            if primary_ready_at is None:
                primary_ready_at = now
            # Give the preferred dual writer a short head start without
            # spending the full discovery budget on a primary-only launch.
            available_until = min(deadline, primary_ready_at + DUAL_PREFERENCE_SECONDS)
            if now >= available_until:
                return 'primary', '/laser_mapping', primary
        if now >= deadline:
            raise MapSaveError('No active map save service (/dual_map_save or /map_save).')
        rclpy.spin_once(node, timeout_sec=min(available_until - now, 0.1))


def await_response(node, future, description, deadline=None):
    timeout = None if deadline is None else max(0.0, deadline - time.monotonic())
    rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
    if not future.done() or future.cancelled():
        raise MapSaveError(f'No response {description}.')
    return future.result()


def verify_writer(node, mode, writer, expected_path):
    parameters = node.create_client(GetParameters, f'{writer}/get_parameters')
    deadline = time.monotonic() + PARAMETER_SECONDS
    if not parameters.wait_for_service(timeout_sec=PARAMETER_SECONDS):
        raise MapSaveError(f'Could not discover parameters for {writer}.')

    names = ['map_file_path']
    if mode == 'primary':
        names.append('pcd_save.pcd_save_en')
    request = GetParameters.Request(names=names)
    response = await_response(
        node, parameters.call_async(request), f'while checking parameters on {writer}', deadline,
    )
    if len(response.values) != len(names):
        raise MapSaveError(f'{writer} returned an invalid parameter response.')

    if mode == 'primary':
        enabled = response.values[1]
        if enabled.type != ParameterType.PARAMETER_BOOL:
            raise MapSaveError(f'{writer} did not return a pcd_save.pcd_save_en boolean.')
        if not enabled.bool_value:
            raise PrimaryPcdDisabled('FAST-LIO PCD saving is disabled and the dual writer is unavailable.')
    output_path = response.values[0]
    if output_path.type != ParameterType.PARAMETER_STRING:
        raise MapSaveError(f'{writer} did not return a map_file_path string.')
    if canonical_output(output_path.string_value) != expected_path:
        raise MapSaveError(
            f'{writer} is saving to {output_path.string_value!r}, expected {expected_path!r}.'
        )


def request_map_save(node, expected_path):
    dual = node.create_client(Trigger, '/dual_map_save')
    primary = node.create_client(Trigger, '/map_save')
    deadline = time.monotonic() + DISCOVERY_SECONDS
    mode, writer, service = choose_writer(node, dual, primary, deadline)
    try:
        verify_writer(node, mode, writer, expected_path)
    except PrimaryPcdDisabled:
        if not dual.wait_for_service(timeout_sec=max(0.0, deadline - time.monotonic())):
            raise
        mode, writer, service = 'dual', '/dual_mid360_map', dual
        verify_writer(node, mode, writer, expected_path)
    print(f'>>> Saving {mode} PCD from {writer}', file=sys.stderr, flush=True)
    # Once the writer accepts the request, wait for its definitive response.
    # The file transaction must not roll back while that writer is still active.
    response = await_response(
        node, service.call_async(Trigger.Request()), f'from {writer} after requesting the PCD',
        deadline=time.monotonic() + SAVE_TIMEOUT_SECONDS,
    )
    if not response.success:
        raise MapSaveError(response.message or f'{writer} reported that the map was not saved.')
    if response.message:
        print(response.message, file=sys.stderr)
    return mode


def main():
    if len(sys.argv) != 2:
        print('Usage: request_map_save.py ABSOLUTE_PCD_PATH', file=sys.stderr)
        return 2

    os.environ['RCUTILS_LOGGING_USE_STDOUT'] = '0'
    try:
        expected_path = canonical_output(sys.argv[1])
        rclpy.init(args=[])
        node = None
        try:
            node = rclpy.create_node(
                'foxglove_request_map_save', enable_rosout=False, start_parameter_services=False,
            )
            mode = request_map_save(node, expected_path)
        finally:
            if node is not None:
                node.destroy_node()
            rclpy.try_shutdown()
    except (RuntimeError, ValueError, OSError) as error:
        print(f'Error: {error}', file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        return 130

    print(mode)
    return 0


if __name__ == '__main__':
    sys.exit(main())
