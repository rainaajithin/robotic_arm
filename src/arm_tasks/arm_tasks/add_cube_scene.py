import rclpy
from rclpy.node import Node
from moveit_msgs.msg import CollisionObject
from shape_msgs.msg import SolidPrimitive
from geometry_msgs.msg import Pose
from moveit_msgs.srv import ApplyPlanningScene


class AddCubeScene(Node):
    def __init__(self):
        super().__init__('add_cube_scene')

        self.client = self.create_client(
            ApplyPlanningScene, '/apply_planning_scene'
        )

        while not self.client.wait_for_service(timeout_sec=2.0):
            self.get_logger().info('Waiting for MoveIt planning scene...')

        scene = self.create_scene()
        request = ApplyPlanningScene.Request()
        request.scene = scene

        future = self.client.call_async(request)
        rclpy.spin_until_future_complete(self, future)

        if future.result() and future.result().success:
            self.get_logger().info('Cube added to MoveIt planning scene.')
        else:
            self.get_logger().error('Failed to add cube.')

    def create_scene(self):
        from moveit_msgs.msg import PlanningScene

        scene = PlanningScene()
        scene.is_diff = True

        cube = CollisionObject()
        cube.header.frame_id = 'base_link'
        cube.id = 'cube'

        primitive = SolidPrimitive()
        primitive.type = SolidPrimitive.BOX
        primitive.dimensions = [0.03, 0.03, 0.03]

        pose = Pose()
        pose.position.x = 0.35
        pose.position.y = 0.0
        pose.position.z = 0.015
        pose.orientation.w = 1.0

        cube.primitives.append(primitive)
        cube.primitive_poses.append(pose)
        cube.operation = CollisionObject.ADD

        scene.world.collision_objects.append(cube)
        return scene


def main(args=None):
    rclpy.init(args=args)
    node = AddCubeScene()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()