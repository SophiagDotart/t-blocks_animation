import pybullet as p
import pybullet_data
import time
import simulationHelper as sim
import traceback

# Connect to physics engine
physicsClient = p.connect(p.GUI)

# Basic setup
p.setAdditionalSearchPath(pybullet_data.getDataPath())
p.setGravity(0, 0, -9.81)

# Load ground plane
planeId = p.loadURDF("plane.urdf")



# Create a simple tetrahedron collision shape
vertices = [
    [1, 1, 1],
    [-1, -1, 1],
    [-1, 1, -1],
    [1, -1, -1]
]

meshScale = [0.1, 0.1, 0.1]

tetra_collision = p.createCollisionShape(
    shapeType=p.GEOM_MESH,
    fileName="tetrahedron.obj",
    meshScale=meshScale
)

tetra_visual = p.createVisualShape(
    shapeType=p.GEOM_MESH,
    fileName="tetrahedron.obj",
    meshScale=meshScale,
    rgbaColor=[0.7, 0.2, 0.2, 1]
)

tetra = p.createMultiBody(
    baseMass=1,
    baseCollisionShapeIndex=tetra_collision,
    baseVisualShapeIndex=tetra_visual,
    basePosition=[0, 0, 1]
)

tetra_bot = sim.Tblock(tetra)
tetra_bot2 = sim.Tblock(tetra)

p.changeDynamics(
    tetra,
    -1,
    lateralFriction=1.5,
    rollingFriction=0.1,
    spinningFriction=0.1
)

def eulerToNormal(roll, pitch, yaw):
    return p.getQuaternionFromEuler([roll, pitch, yaw])

def normalToEuler(quaternion):
    return p.getEulerFromQuaternion(quaternion)


# Run simulation
while True:
    try:
        p.stepSimulation()
        keys = p.getKeyboardEvents()

        tetra_bot.updateState()
        tetra_bot2.updateState()

        tetra_bot.checkKeyInput(keys)
        tetra_bot2.checkKeyInput(keys)

        tetra_bot.updateCamera()
        time.sleep(1./240.)
    except Exception as e:
        print(e)
        traceback.print_exc()
        break

