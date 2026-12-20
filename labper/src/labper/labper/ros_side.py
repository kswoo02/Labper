# -*- coding: utf-8 -*-
"""로봇을 움직이는 노드와 따로 도는 ROS 통신: 실행 신호·기록을 보내거나 받는 쪽이 같이 씀 (12-20: 여섯 곳에 똑같이 있던 것을 모음).
자기만의 컨텍스트를 써서 rclpy.init 보다 먼저 만들어도 되고, 제어 spin 에 끼지 않으며, Ctrl+C 를 건드리지 않음.
로봇에는 아무것도 묻지 않음. rclpy 는 쓸 때 불러옴 (ROS 없는 PC 에서도 이 파일은 읽힘)"""
import contextlib
import os

from labper.names import DEFAULT_DOMAIN


def latched(depth):
    """늦게 붙은 쪽도 앞의 것을 받는 설정 (transient_local). 보내는 쪽과 받는 쪽이 같아야 함"""
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    return QoSProfile(depth=depth, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


@contextlib.contextmanager
def side_node(name):
    """with 안에서만 사는 노드. (node, spin) 을 줌: spin(초) 는 온 것을 하나 처리함. 나갈 때 노드와 컨텍스트를 정리함"""
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.signals import SignalHandlerOptions
    ctx = rclpy.Context()
    rclpy.init(context=ctx, domain_id=int(os.environ.get("ROS_DOMAIN_ID", DEFAULT_DOMAIN)), signal_handler_options=SignalHandlerOptions.NO)
    node = None
    try:
        node = rclpy.create_node(name, context=ctx)
        ex = SingleThreadedExecutor(context=ctx)
        ex.add_node(node)
        yield node, lambda s: ex.spin_once(timeout_sec=s)
    finally:
        for fn in (lambda: node and node.destroy_node(), ctx.try_shutdown):
            try:
                fn()
            except Exception:
                pass
