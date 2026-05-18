import pybullet as p
import math

class Tblock:

    def __init__(self, body_id):
        self.body_id = body_id

        self.MOVE_FORCE = 100
        self.TURN_SPEED = 2

        self.position = [0, 0, 0]
        self.velocity = [0, 0, 0]
        self.orientation = [0, 0, 0]
        self.angularVelocity = [0, 0, 0]

    def updateState(self):
        pos, quat = p.getBasePositionAndOrientation(self.body_id)
        vel, angVel = p.getBaseVelocity(self.body_id)
        orient = p.getEulerFromQuaternion(quat)

        self.position = pos
        self.velocity = vel
        self.orientation = orient
        self.angularVelocity = angVel

    def moveRelative(self, forward=0, sideways=0):
        pos, quat = p.getBasePositionAndOrientation(self.body_id)
        roll, pitch, yaw = p.getEulerFromQuaternion(quat)

        forward_x = math.cos(yaw)
        forward_y = math.sin(yaw)
        right_x = -math.sin(yaw)
        right_y = math.cos(yaw)

        fx = forward * forward_x + sideways * right_x
        fy = forward * forward_y + sideways * right_y
        p.applyExternalForce(
            self.body_id,
            -1,
            [fx, fy, 0],
            pos,
            p.WORLD_FRAME
        )


    def rotateBody(self, torque):
        p.applyExternalTorque(
            self.body_id,
            -1,
            [0, 0, torque],
            p.WORLD_FRAME
        )


    def updateCamera(self):
        pos, _ = p.getBasePositionAndOrientation(self.body_id)
        cam = p.getDebugVisualizerCamera()

        distance = cam[10]
        yaw = cam[8]
        pitch = cam[9]

        p.resetDebugVisualizerCamera(
            cameraDistance=distance,
            cameraYaw=yaw,
            cameraPitch=pitch,
            cameraTargetPosition=pos
        )


    def checkKeyInput(self, keys):
        if ord('W') in keys and keys[ord('W')] & p.KEY_IS_DOWN:
            self.moveRelative(forward=self.MOVE_FORCE)
        if ord('S') in keys and keys[ord('S')] & p.KEY_IS_DOWN:
            self.moveRelative(forward=-self.MOVE_FORCE)
        if ord('A') in keys and keys[ord('A')] & p.KEY_IS_DOWN:
            self.moveRelative(sideways=-self.MOVE_FORCE)
        if ord('D') in keys and keys[ord('D')] & p.KEY_IS_DOWN:
            self.moveRelative(sideways=self.MOVE_FORCE)
        if ord('Q') in keys and keys[ord('Q')] & p.KEY_IS_DOWN:
            self.rotateBody(self.TURN_SPEED)
        if ord('E') in keys and keys[ord('E')] & p.KEY_IS_DOWN:
            self.rotateBody(-self.TURN_SPEED)
