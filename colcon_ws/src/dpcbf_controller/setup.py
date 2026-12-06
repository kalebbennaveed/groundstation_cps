from glob import glob
from setuptools import find_packages, setup

setup(
    name='dpcbf_controller', version='0.1.0', packages=find_packages(),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/dpcbf_controller']),
        ('share/dpcbf_controller', ['package.xml', 'LICENSE', 'core_source.json', 'scenario_source.json']),
        ('share/dpcbf_controller/config', glob('config/*.yaml')),
        ('share/dpcbf_controller/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools', 'numpy', 'scipy', 'jax'],
    zip_safe=False, maintainer='CPS Lab', maintainer_email='cps@example.com',
    description='DPCBF-QP with nonlinear propagation and PX4 trajectory setpoints',
    license='MIT', tests_require=['pytest'],
    entry_points={'console_scripts': ['controller = dpcbf_controller.node:main']},
)
