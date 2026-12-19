import numpy as np

def standard_dh_matrix(theta, d, alpha, a):
    ct, st = np.cos(theta), np.sin(theta)
    ca, sa = np.cos(alpha), np.sin(alpha)
    
    return np.array([
        [ct, -st * ca, st * sa,  a * ct],
        [st, ct * ca,  -ct * sa, a * st],
        [0,  sa,       ca,       d],
        [0,  0,        0,        1]])

def dh_table(theta):
    dh_params = [
            [theta[0],    243.3,  -90,   0],
            [theta[1]-90,    0.0,  180,   200],
            [theta[2]-90,    0.0,  90, 87],
            [theta[3],    227.6,   90,  0],
            [theta[4],      0.0,   -90,   0],
            [theta[5],     61.5,  0,   0]]
    return dh_params

q_home = [0, 0, 0, 0, 0, 0]
theta = [22.2, -15.6, 90.5, 21.8, -49.0, 52.6]

dh_params = dh_table(theta)
print(dh_params)

T_base_to_end = np.eye(4)
    
for i in range(6):
    theta_offset, d, alpha, a = dh_params[i]
    
    theta_rad = np.deg2rad(q_home[i] + theta_offset)
    alpha_rad = np.deg2rad(alpha)
    
    T_i = standard_dh_matrix(theta_rad, d, alpha_rad, a)
    T_base_to_end = T_base_to_end @ T_i

print(np.round(T_base_to_end, 4))

position = T_base_to_end[:3, 3]
rotation_matrix = T_base_to_end[:3, :3]
print("\nEnd-Effector Position (x, y, z) [mm]:", np.round(position, 2))

roll = rotation_matrix[:,0]
pitch = rotation_matrix[:,1]
yaw = rotation_matrix[:,2]
print(f'roll is {roll}\n pitch is {pitch}\n yaw is {yaw}\n')

from scipy.spatial.transform import Rotation as R

quaternion = [-0.16093, 0.21574, -0.70659, 0.65444]
# quaternion = [-1, 0.00, 0.0, 0.0] # [x, y, z, w]

rot_matrix = R.from_quat(quaternion).as_matrix()

print(np.round(rot_matrix, 4))








import numpy as np
import yaml

tf_string = """
transforms:
- header:
    stamp:
      sec: 1794670403
      nanosec: 982229925
    frame_id: camera
  child_frame_id: '1'
  transform:
    translation:
      x: 0.009538004321776712
      y: 0.08353385408609604
      z: 1.0430456195066773
    rotation:
      x: -0.997840113449009
      y: -0.004956842832688171
      z: 0.06391987504963917
      w: 0.014310390450279901

"""

# Parse YAML string
data = yaml.safe_load(tf_string)

# Extract transform
transform = data["transforms"][0]["transform"]

# Translation array [x, y, z]
t = transform["translation"]
translation = np.array([t["x"], t["y"], t["z"]])

# Rotation quaternion array [x, y, z, w]
r = transform["rotation"]
quaternion = np.array([r["x"], r["y"], r["z"], r["w"]])

print("Translation:", translation)
print("Rotation:", quaternion)


import numpy as np
from scipy.spatial.transform import Rotation as R

# translation = [-0.002912831094598686, -0.0062890540921797045, 0.9972088849664833]
# translation = [-0.08077811620167528, -0.10724018609386167, 1.2767228069746284]
# translation = [-0.00, -0.00, 1.0]
# quaternion = [-0.9963773646700305, 0.008595434124130254, 0.08284801732266378, 0.017160178062197762] # [x, y, z, w]
# quaternion = [-0.9943686178909859, 0.027165717704671608, -0.015596224911894064, 0.10124146039868331] # [x, y, z, w]
# quaternion = [-0.9972470326357937, 0.009630944124439635, 0.0730836627666933, 0.008023655711701046] # [x, y, z, w]
# quaternion = [-1, 0.00, 0.0, 0.0] # [x, y, z, w]

rot_matrix = R.from_quat(quaternion).as_matrix()
T = np.eye(4)
T[:3, :3] = rot_matrix
T[:3, 3] = translation

print("Transformation Matrix:\n", T)

R_T_M = [[0,0,-1,1],
        [-1,0,0,0],
        [0,1,0,0.1],
        [0,0,0,1]]
# R_T_M = [[0,0,1,1],
#         [0,1,0,0],
#         [1,0,0,0.108],
#         [0,0,0,1]]
R_T_M = np.array(R_T_M)
print(R_T_M)

R_T_M @ np.linalg.inv(T)

c = R_T_M @ T
print(c)

c[:3, :3]

rot_from_matrix = R.from_matrix(c[:3, :3])
quat = rot_from_matrix.as_quat()  # Returns [x, y, z, w]
print("Quaternion [x, y, z, w]:", quat)



# # Introduction to the JupyterLab and Jupyter Notebooks
# 
# This is a short introduction to two of the flagship tools created by [the Jupyter Community](https://jupyter.org).
# 
# > **⚠️Experimental!⚠️**: This is an experimental interface provided by the [JupyterLite project](https://jupyterlite.readthedocs.io/en/latest/). It embeds an entire JupyterLab interface, with many popular packages for scientific computing, in your browser. There may be minor differences in behavior between JupyterLite and the JupyterLab you install locally. You may also encounter some bugs or unexpected behavior. To report any issues, or to get involved with the JupyterLite project, see [the JupyterLite repository](https://github.com/jupyterlite/jupyterlite/issues?q=is%3Aissue+is%3Aopen+sort%3Aupdated-desc).
# 
# ## JupyterLab 🧪
# 
# **JupyterLab** is a next-generation web-based user interface for Project Jupyter. It enables you to work with documents and activities such as Jupyter notebooks, text editors, terminals, and custom components in a flexible, integrated, and extensible manner. It is the interface that you're looking at right now.
# 
# **For an overview of the JupyterLab interface**, see the **JupyterLab Welcome Tour** on this page, by going to `Help -> Welcome Tour` and following the prompts.
# 
# > **See Also**: For a more in-depth tour of JupyterLab with a full environment that runs in the cloud, see [the JupyterLab introduction on Binder](https://mybinder.org/v2/gh/jupyterlab/jupyterlab-demo/HEAD?urlpath=lab/tree/demo).
# 
# ## Jupyter Notebooks 📓
# 
# **Jupyter Notebooks** are a community standard for communicating and performing interactive computing. They are a document that blends computations, outputs, explanatory text, mathematics, images, and rich media representations of objects.
# 
# JupyterLab is one interface used to create and interact with Jupyter Notebooks.
# 
# **For an overview of Jupyter Notebooks**, see the **JupyterLab Welcome Tour** on this page, by going to `Help -> Notebook Tour` and following the prompts.
# 
# > **See Also**: For a more in-depth tour of Jupyter Notebooks and the Classic Jupyter Notebook interface, see [the Jupyter Notebook IPython tutorial on Binder](https://mybinder.org/v2/gh/ipython/ipython-in-depth/HEAD?urlpath=tree/binder/Index.ipynb).
# 
# ## An example: visualizing data in the notebook ✨
# 
# Below is an example of a code cell. We'll visualize some simple data using two popular packages in Python. We'll use [NumPy](https://numpy.org/) to create some random data, and [Matplotlib](https://matplotlib.org) to visualize it.
# 
# Note how the code and the results of running the code are bundled together.



from matplotlib import pyplot as plt
import numpy as np

# Generate 100 random data points along 3 dimensions
x, y, scale = np.random.randn(3, 100)
fig, ax = plt.subplots()

# Map each onto a scatterplot we'll create with Matplotlib
ax.scatter(x=x, y=y, c=scale, s=np.abs(scale)*500)
ax.set(title="Some random data, created with JupyterLab!")
plt.show()

# ## Next steps 🏃
# 
# This is just a short introduction to JupyterLab and Jupyter Notebooks. See below for some more ways to interact with tools in the Jupyter ecosystem, and its community.
# 
# ### Other notebooks in this demo
# 
# Here are some other notebooks in this demo. Each of the items below corresponds to a file or folder in the **file browser to the left**.
# 
# - [**`Lorenz.ipynb`**](Lorenz.ipynb) uses Python to demonstrate interactive visualizations and computations around the [Lorenz system](https://en.wikipedia.org/wiki/Lorenz_system). It shows off basic Python functionality, including more visualizations, data structures, and scientific computing libraries.
# - [**`r.ipynb`**](r.ipynb) demonstrates the R programming language for statistical computing and data analysis.
# - [**`cpp.ipynb`**](cpp.ipynb) demonstrates the C++ programming language for scientific computing and data analysis.
# - [**`sqlite.ipynb`**](sqlite.ipynb) demonstrates how an in-browser sqlite kernel to run your own SQL commands from the notebook. It uses the [jupyterlite/xeus-sqlite-kernel](https://github.com/jupyterlite/xeus-sqlite-kernel).
# - [**`Mandelbrot.ipynb`**](Mandelbrot.ipynb) uses Fortran to compute and display the Mandelbrot set.
# 
# ### Other sources of information in Jupyter
# 
# - **More on using JupyterLab**: See [the JupyterLab documentation](https://jupyterlab.readthedocs.io/en/stable/) for more thorough information about how to install and use JupyterLab.
# - **More interactive demos**: See [try.jupyter.org](https://try.jupyter.org) for more interactive demos with the Jupyter ecosystem.
# - **Learn more about Jupyter**: See [the Jupyter community documentation](https://docs.jupyter.org) to learn more about the project, its community and tools, and how to get involved.
# - **Join our discussions**: The [Jupyter Community Forum](https://discourse.jupyter.org) is a place where many in the Jupyter community ask questions, help one another, and discuss issues around interactive computing and our ecosystem.

