from setuptools import setup

name = "wheeled_biped_robot"
setup(name=name, version="0.1.0", packages=[name],
      data_files=[("share/ament_index/resource_index/packages", ["resource/" + name]),
                  ("share/" + name, ["package.xml"])],
      install_requires=["setuptools"],
      entry_points={"console_scripts": [f"bridge = {name}.bridge:main"]})
