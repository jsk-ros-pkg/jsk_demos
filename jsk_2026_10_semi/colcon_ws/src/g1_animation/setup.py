from glob import glob

from setuptools import find_packages, setup

package_name = 'g1_animation'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='mech-user',
    maintainer_email='uamea1987@gmail.com',
    description='Expressive upper-body animations of the G1 (action server)',
    license='BSD-3-Clause',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'animation_server = g1_animation.server:main',
            'animate = g1_animation.server:cli',
        ],
    },
)
