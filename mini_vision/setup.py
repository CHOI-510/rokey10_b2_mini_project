from setuptools import setup, find_packages
from glob import glob
package_name = 'mini_vision'
setup(name=package_name, version='0.1.0', packages=find_packages(),
      data_files=[('share/ament_index/resource_index/packages', ['resource/'+package_name]),
                  ('share/'+package_name,['package.xml']),
                  ('share/'+package_name+'/launch',glob('launch/*.launch.py')),
                  ('share/'+package_name+'/config',glob('config/*.yaml'))],
      install_requires=['setuptools'], zip_safe=True,
      maintainer='mini project team', maintainer_email='team@example.com',
      description='RC car tracking starter', license='Apache-2.0',
      entry_points={'console_scripts': ['global_detector = mini_vision.global_detector:main', 'local_detector = mini_vision.local_detector:main']})
