from setuptools import find_packages, setup

package_name = 'retail_perception'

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
    description='Camera model, dataset collection and item localisation',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'collect_data = retail_perception.collect_data:main',
            'item_locator = retail_perception.item_locator:main',
        ],
    },
)
