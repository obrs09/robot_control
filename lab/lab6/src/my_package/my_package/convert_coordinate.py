import numpy as np
from scipy.spatial.transform import Rotation

#Camera Intrinsics
K =np.array([[1866.93795,    0.     ,  552.52378,
            0.     , 1715.52611,  164.22082,
            0.     ,    0.     ,    1.     ]])

# Data from YAML transform
translation = [-0.07632628021369259, 0.2622706167560559, 1.2781254579798222]
quaternion = [
    -0.9751005017456691,
    -0.031568260332890466,
    -0.1943433976928729,
    -0.10204459911278543,
]  # [x, y, z, w]

# Convert to Rotation Matrix and Translation Vector
r = Rotation.from_quat(quaternion)
R_cam2tag = r.as_matrix()
T_cam2tag = np.array(translation).reshape(3, 1)

def pixel_to_world(pixel_uv, K=K, R_cam2tag=R_cam2tag, t_cam2tag=T_cam2tag):
  """Transforms a pixel (u, v) into 3D coordinates on the AprilTag's plane (Z_tag = 0)."""
  u, v = pixel_uv

  # 1. Pixel to normalized ray in Camera Frame (Fixed typo: linalg.inv)
  p_homo = np.array([u, v, 1.0])
  ray_cam = np.linalg.inv(K) @ p_homo

  # 2. Camera to Tag Transformation
  R_cam2tag_inv = R_cam2tag.T
  t_cam2tag_inv = -R_cam2tag_inv @ t_cam2tag.reshape(3, 1)

  # 3. Ray origin and direction in Tag Frame
  origin_tag = t_cam2tag_inv.flatten()
  ray_tag = R_cam2tag_inv @ ray_cam

  # 4. Solve for scale 's' where Z_tag = 0
  # origin_tag[2] + s * ray_tag[2] = 0  =>  s = -origin_tag[2] / ray_tag[2]
  s = -origin_tag[2] / ray_tag[2]

  # 5. Compute 3D point in Tag frame
  p_tag = origin_tag + s * ray_tag

  return p_tag


"""transforms:
- header:
    stamp:
      sec: 1793393520
      nanosec: 675057902
    frame_id: camera
  child_frame_-0.1943433976928729id: '1'
  transform:
    translation:
      x: -0.07632628021369259
      y: 0.2622706167560559
      z: 1.2781254579798222
    rotation:
      x: -0.9751005017456691
      y: -0.031568260332890466
      z: -0.1943433976928729
      w: -0.10204459911278543
"""

# Example pixel you want to project onto the tag plane
pixel = [608.5, 389]

# Run the function
world_point = pixel_to_world(pixel, K, R_cam2tag, t_cam2tag)
print("3D Point on Tag Plane (Tag Frame):", world_point)