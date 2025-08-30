# setup.py (수정 완료된 버전)

import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'xycar_humble'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    # 이 data_files 부분이 launch 파일을 설치에 포함시키는 역할을 합니다.
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # ▼▼▼▼▼▼▼▼▼▼▼▼▼▼▼ 이 줄을 추가해야 합니다! ▼▼▼▼▼▼▼▼▼▼▼▼▼▼▼
        (os.path.join('share', package_name, 'launch'), glob(os.path.join('launch', '*.launch.py'))),
        # ▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲ 이 줄을 추가해야 합니다! ▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='xytron',
    maintainer_email='xytron@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'state_node = xycar_humble.state2:main',
            'cone_node = xycar_humble.CONE2test:main',
            'lane_node = xycar_humble.ll:main',
            'obs_node = xycar_humble.obs:main',
        ],
    },
)
