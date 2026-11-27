from setuptools import find_packages, setup

package_name = 'practica1'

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
    maintainer='laboratorio',
    maintainer_email='adriianfdzm@gmail.com',
    description='Extracción de la posición, velocidad y aceleración de las articulaciones '
                'del UR3e durante trayectorias joint, lineal y circular.',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'control_robot = practica1.control_robot:main',
            'suscriptor_articulaciones = practica1.suscriptor_articulaciones:main',
        ],
    },
)
