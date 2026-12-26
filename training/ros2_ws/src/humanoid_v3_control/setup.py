from glob import glob
from setuptools import setup
n = "humanoid_v3_control"
setup(name=n, version="1.0.0", packages=[n], data_files=[("share/ament_index/resource_index/packages", ["resource/" + n]), ("share/" + n, ["package.xml"]), ("share/" + n + "/launch", glob("launch/*.py"))],
      install_requires=["setuptools"], zip_safe=True, maintainer="you", maintainer_email="you@example.com", license="Apache-2.0", description="Humanoid V3 control",
      entry_points={"console_scripts": [f"{k} = {n}.{k}:main" for k in ("policy_node", "sim_node", "can_node")]})
