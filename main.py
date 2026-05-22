import pybullet as p
import pybullet_data
import time
import traceback

from simulationHelper import TBlock


def setup_physics():
    physicsClient = p.connect(p.GUI)
    p.configureDebugVisualizer(
        p.COV_ENABLE_KEYBOARD_SHORTCUTS,
        0
    )
    p.setAdditionalSearchPath(pybullet_data.getDataPath())
    p.setGravity(0, 0, -9.81)
    p.loadURDF("plane.urdf")
    return physicsClient


def create_shapes():
    meshScale = [0.1, 0.1, 0.1]
    collision_shape = p.createCollisionShape(
        shapeType=p.GEOM_MESH,
        fileName="tetrahedron.obj",
        meshScale=meshScale
    )
    visual_shape = p.createVisualShape(
        shapeType=p.GEOM_MESH,
        fileName="tetrahedron.obj",
        meshScale=meshScale,
        rgbaColor=[0.8, 0.2, 0.2, 1]
    )
    return collision_shape, visual_shape


def create_robot(collision_shape, visual_shape, start_pos):
    body_id = p.createMultiBody(
        baseMass=1,
        baseCollisionShapeIndex=collision_shape,
        baseVisualShapeIndex=visual_shape,
        basePosition=start_pos
    )
    p.changeDynamics(
        body_id,
        -1,
        lateralFriction=1.5,
        rollingFriction=0.1,
        spinningFriction=0.1,
        linearDamping=0.4,
        angularDamping=0.9
    )
    return TBlock(body_id)


def main():
    setup_physics()
    collision_shape, visual_shape = create_shapes()
    robots = []
    robots.append(
        create_robot(
            collision_shape,
            visual_shape,
            [0, 0, 1]
        )
    )
    #robots.append(
    #    create_robot(
    #        collision_shape,
    #        visual_shape,
    #        [1, 0, 1]
    #    )
    #)
    robots.append(
        create_robot(
            collision_shape,
            visual_shape,
            [1, 1, 1]
        )
    )
    selected_robot = 0
    while True:
        try:
            p.stepSimulation()
            keys = p.getKeyboardEvents()
            for robot in robots:
                robot.update_state()
            robots[selected_robot].check_key_input(keys)
            robots[selected_robot].actuator_input(keys)
            robots[selected_robot].draw_actuators()
            robots[selected_robot].update_camera()
            if ord('Z') in keys:
                print("Changing selected robot; Z")
                selected_robot = (selected_robot - 1) % len(robots)
            if ord('X') in keys and keys[ord('X')] & p.KEY_WAS_TRIGGERED:
                print("Changing selected robot; X")
                selected_robot = (selected_robot + 1) % len(robots)
            time.sleep(1 / 240)
        except Exception as e:
            print(e)
            traceback.print_exc()
            break


if __name__ == "__main__":
    main()
