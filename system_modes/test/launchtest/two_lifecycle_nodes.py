from lifecycle_msgs.srv import ChangeState
from rcl_interfaces.msg import SetParametersResult

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter

from system_modes_msgs.srv import ChangeMode


class FakeLifecycleNode(Node):

    def __init__(self, name, ns=''):
        super().__init__(name, namespace=ns)

        self.declare_parameter('foo', 0.0)
        self.declare_parameter('bar', 'ZERO')
        self.add_on_set_parameters_callback(self.parameter_callback)

        # State change service
        self.srv = self.create_service(
            ChangeState,
            self.get_name() + '/change_state',
            self.change_state_callback)

    def parameter_callback(self, params):
        for p in params:
            if p.name == 'bar' and p.type_ == Parameter.Type.STRING:
                self.get_logger().info('Parameter %s/%s:%s:%s' % (
                    ('' if self.get_namespace() == '/' else self.get_namespace()),
                    self.get_name(),
                    p.name,
                    p.value))
            if p.name == 'foo' and p.type_ == Parameter.Type.DOUBLE:
                self.get_logger().info('Parameter %s/%s:%s:%s' % (
                    ('' if self.get_namespace() == '/' else self.get_namespace()),
                    self.get_name(),
                    p.name,
                    p.value))
        return SetParametersResult(successful=True)

    def change_state_callback(self, request, response):
        response.success = True
        self.get_logger().info('Transition %s/%s:%s' % (
            ('' if self.get_namespace() == '/' else self.get_namespace()),
            self.get_name(),
            request.transition.label))

        return response


class LifecycleClient(Node):

    def __init__(self):
        super().__init__('system_modes_test_client')

        self.clis = self.create_client(ChangeState, '/sys/change_state')
        if not self.clis.wait_for_service(timeout_sec=10.0):
            raise TimeoutError('Service unavailable: %s' % self.clis.srv_name)
        self.reqs = ChangeState.Request()

        self.clim = self.create_client(ChangeMode, '/sys/change_mode')
        if not self.clim.wait_for_service(timeout_sec=10.0):
            raise TimeoutError('Service unavailable: %s' % self.clim.srv_name)
        self.reqm = ChangeMode.Request()

    def configure_system(self):
        self.reqs.transition.id = 1
        self.reqs.transition.label = 'configure'
        return self.clis.call_async(self.reqs)

    def activate_system(self):
        self.reqs.transition.id = 3
        self.reqs.transition.label = 'activate'
        return self.clis.call_async(self.reqs)

    def change_mode(self, mode):
        self.reqm.mode_name = mode
        return self.clim.call_async(self.reqm)


def main(args=None):
    rclpy.init(args=args)
    try:
        executor = SingleThreadedExecutor()
        node_a = FakeLifecycleNode('A')
        node_b = FakeLifecycleNode('B', ns='foo')

        executor.add_node(node_a)
        executor.add_node(node_b)

        lc = LifecycleClient()
        executor.add_node(lc)

        try:
            for operation, request in (
                ('configure', lc.configure_system),
                ('activate', lc.activate_system),
                ('change mode', lambda: lc.change_mode('CC')),
            ):
                future = request()
                executor.spin_until_future_complete(future, timeout_sec=8)
                if not future.done():
                    raise TimeoutError(f'System {operation} did not respond')
                if not future.result().success:
                    raise RuntimeError(f'System {operation} failed')
            executor.spin()
        finally:
            executor.shutdown()
            lc.destroy_node()
            node_a.destroy_node()
            node_b.destroy_node()
    except (ExternalShutdownException, KeyboardInterrupt):
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
