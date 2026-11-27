from glob import glob

from setuptools import find_packages, setup

package_name = 'practica2'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='laboratorio',
    maintainer_email='adriianfdzm@gmail.com',
    description=('Ingesta, calibración y corrección de imágenes de una cámara USB '
                 'con ROS 2 y OpenCV'),
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'suscriptor_camara = practica2.suscriptor_camara:main',
            'corrector_camara = practica2.corrector_camara:main',
        ],
    },
)
