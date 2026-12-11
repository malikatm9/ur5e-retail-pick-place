from setuptools import find_packages, setup

package_name = 'retail_planning'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='malika',
    maintainer_email='malikamanilal1234@gmail.com',
    description='Planning scene and motion goals for the retail shelf',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'scene_setup = retail_planning.scene_setup:main',
            'goto_pose = retail_planning.goto_pose:main',
            'goto_joints = retail_planning.goto_joints:main',
        ],
    },
)
