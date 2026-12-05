from glob import glob
from setuptools import setup

paquete = 'shakey_logistica'

setup(
    name=paquete,
    version='0.1.0',
    packages=[paquete],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + paquete]),
        ('share/' + paquete, ['package.xml']),
        ('share/' + paquete + '/config', glob('config/*.yaml')),
        ('share/' + paquete + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Edwin Salazar',
    description='Logistica autonoma del MentorPi',
    license='MIT',
    entry_points={
        'console_scripts': [
            'logistica_auto = shakey_logistica.logistica_auto:main',
            'mision_mqtt = shakey_logistica.mision_mqtt:main',
        ],
    },
)
