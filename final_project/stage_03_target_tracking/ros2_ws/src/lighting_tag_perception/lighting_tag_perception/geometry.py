"""Small rigid-transform helpers using ROS quaternion order x,y,z,w."""
import numpy as np
from scipy.spatial.transform import Rotation


def pose_matrix(pose):
    result = np.eye(4)
    result[:3, :3] = Rotation.from_quat([pose.orientation.x, pose.orientation.y,
                                        pose.orientation.z, pose.orientation.w]).as_matrix()
    result[:3, 3] = [pose.position.x, pose.position.y, pose.position.z]
    return result


def transform_matrix(transform):
    result = np.eye(4)
    q = transform.rotation
    result[:3, :3] = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
    t = transform.translation
    result[:3, 3] = [t.x, t.y, t.z]
    return result


def fill_pose(pose, matrix):
    pose.position.x, pose.position.y, pose.position.z = map(float, matrix[:3, 3])
    q = Rotation.from_matrix(matrix[:3, :3]).as_quat()
    pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = map(float, q)
    return pose

