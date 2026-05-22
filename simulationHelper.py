import pybullet as p
import math


class TBlock:

    def __init__(self, body_id):
        self.body_id = body_id
        self.move_force = 2000
        self.turn_force = 200

        self.position = [0, 0, 0]
        self.velocity = [0, 0, 0]
        self.orientation = [0, 0, 0]
        self.angular_velocity = [0, 0, 0]
        self.actuators = [0, 0, 0, 0]
        self.actuator_lengths = [0, 0, 0, 0]
        self.local_corners = [
            [ 0.1,  0.1,  0.1],
            [-0.1, -0.1,  0.1],
            [-0.1,  0.1, -0.1],
            [ 0.1, -0.1, -0.1]
        ]
        self.max_extension = 0.3
        self.debug_lines = []

    def update_state(self):
        pos, quat = p.getBasePositionAndOrientation(
            self.body_id
        )
        vel, ang_vel = p.getBaseVelocity(
            self.body_id
        )
        orient = p.getEulerFromQuaternion(quat)
        self.position = pos
        self.velocity = vel
        self.orientation = orient
        self.angular_velocity = ang_vel

    def move_relative(self, forward=0, sideways=0):

        yaw = self.orientation[2]

        forward_x = math.cos(yaw)

        forward_y = math.sin(yaw)

        right_x = -math.sin(yaw)

        right_y = math.cos(yaw)

        fx = (
            forward * forward_x
            +
            sideways * right_x
        )

        fy = (
            forward * forward_y
            +
            sideways * right_y
        )

        p.applyExternalForce(
            self.body_id,
            -1,
            [fx, fy, 0],
            self.position,
            p.WORLD_FRAME
        )

    def rotate(self, torque):

        p.applyExternalTorque(
            self.body_id,
            -1,
            [0, 0, torque],
            p.WORLD_FRAME
        )

    def check_key_input(self, keys):

        if ord('W') in keys:
            self.move_relative(
                forward=self.move_force
            )
            print("W pressed")

        if ord('S') in keys and keys[ord('S')] & p.KEY_IS_DOWN:
            print("S pressed")
            self.move_relative(
                forward=-self.move_force
            )

        if ord('A') in keys and keys[ord('A')] & p.KEY_IS_DOWN:

            self.move_relative(
                sideways=-self.move_force
            )

        if ord('D') in keys and keys[ord('D')] & p.KEY_IS_DOWN:

            self.move_relative(
                sideways=self.move_force
            )

        if ord('Q') in keys and keys[ord('Q')] & p.KEY_IS_DOWN:

            self.rotate(self.turn_force)

        if ord('E') in keys and keys[ord('E')] & p.KEY_IS_DOWN:

            self.rotate(-self.turn_force)

    def update_camera(self):

        cam = p.getDebugVisualizerCamera()

        distance = cam[10]

        yaw = cam[8]

        pitch = cam[9]

        p.resetDebugVisualizerCamera(
            cameraDistance=distance,
            cameraYaw=yaw,
            cameraPitch=pitch,
            cameraTargetPosition=self.position
        )
    
    def actuator_input(self, keys):
        speed = 0.01
        if ord('1') in keys:
            print("Pressed 1, open actuator")
            self.actuator_lengths[0] += speed
        if ord('2') in keys and keys[ord('2')] & p.KEY_IS_DOWN:
            print("Pressed 2")
            self.actuator_lengths[1] += speed
        if ord('3') in keys and keys[ord('3')] & p.KEY_IS_DOWN:
            print("Pressed 3")
            self.actuator_lengths[2] += speed
        if ord('4') in keys and keys[ord('4')] & p.KEY_IS_DOWN:
            self.actuator_lengths[3] += speed
        for i in range(4):
            self.actuator_lengths[i] = min(
                self.max_extension,
                max(0, self.actuator_lengths[i])
            )

    def draw_actuators(self):
        quat = p.getQuaternionFromEuler(
            self.orientation
        )
        rot = p.getMatrixFromQuaternion(quat)
        for i in range(4):
            local = self.local_corners[i]
            world_corner = [
                self.position[0]
                + rot[0] * local[0]
                + rot[1] * local[1]
                + rot[2] * local[2],

                self.position[1]
                + rot[3] * local[0]
                + rot[4] * local[1]
                + rot[5] * local[2],

                self.position[2]
                + rot[6] * local[0]
                + rot[7] * local[1]
                + rot[8] * local[2]
            ]
            extension = max(
                0.02,
                self.actuator_lengths[i]
            )
            direction = [
                rot[0] * local[0]
                + rot[1] * local[1]
                + rot[2] * local[2],

                rot[3] * local[0]
                + rot[4] * local[1]
                + rot[5] * local[2],

                rot[6] * local[0]
                + rot[7] * local[1]
                + rot[8] * local[2]
            ]
            length = math.sqrt(direction[0]**2 + direction[1]**2 + direction[2]**2)
            direction = [
                direction[0] / length,
                direction[1] / length,
                direction[2] / length
            ]
            tip = [
                world_corner[0] + direction[0] * extension,
                world_corner[1] + direction[1] * extension,
                world_corner[2] + direction[2] * extension
            ]
            p.addUserDebugLine(
                world_corner,
                tip,
                [0, 1, 0],
                3
            )
