from glob import glob

from setuptools import setup

package_name = 'aivisspeech'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
        ('share/' + package_name + '/launch', glob('launch/*.xml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='uamea',
    description='AivisSpeech Engine text-to-speech (voicevox compatible ROS interface)',
    license='MIT',
    entry_points={
        'console_scripts': [
            'request_synthesis = aivisspeech.request_synthesis:main',
            # sound_play (output_type:=wav) runs `text2wave` found on PATH
            'text2wave = aivisspeech.request_synthesis:text2wave_main',
            'text_to_sound_request = aivisspeech.text_to_sound_request:main',
            'list_speakers = aivisspeech.client:list_speakers_main',
            'run_aivisspeech_docker = aivisspeech.run_docker:main',
        ],
    },
)
