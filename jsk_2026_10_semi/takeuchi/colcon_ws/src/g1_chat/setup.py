from glob import glob

from setuptools import find_packages, setup

package_name = 'g1_chat'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='mech-user',
    maintainer_email='uamea1987@gmail.com',
    description='Voice chat for the G1 (Gemini)',
    license='BSD-3-Clause',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'chat_node = g1_chat.chat_node:main',
            'chat_cli = g1_chat.chat_node:cli',
        ],
    },
)
