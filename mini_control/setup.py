from setuptools import setup, find_packages
from glob import glob
package_name = 'mini_control'
setup(name=package_name, version='0.1.0', packages=find_packages(),
      data_files=[('share/ament_index/resource_index/packages', ['resource/'+package_name]),
                  ('share/'+package_name,['package.xml']),
                  ('share/'+package_name+'/launch',glob('launch/*.launch.py')),
                  ('share/'+package_name+'/config',glob('config/*.yaml'))],
      install_requires=['setuptools'], zip_safe=True,
      maintainer='mini project team', maintainer_email='team@example.com',
      description='RC car tracking starter', license='Apache-2.0',
      entry_points={'console_scripts': ['controller = mini_control.controller_node:main', 'velocity_arbiter = mini_control.velocity_arbiter:main','experiment_recorder = mini_control.experiment_recorder:main']})
