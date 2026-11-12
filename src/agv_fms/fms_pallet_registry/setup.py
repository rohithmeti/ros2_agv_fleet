from setuptools import setup

setup(
    name='fms_pallet_registry',
    version='0.1.0',
    packages=['fms_pallet_registry'],
    data_files=[('share/ament_index/resource_index/packages', ['resource/fms_pallet_registry']),
                ('share/fms_pallet_registry', ['package.xml'])],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='rohith',
    maintainer_email='rohithmeti03@gmail.com',
    description='agv_fms pallet registry',
    license='Apache-2.0',
    entry_points={'console_scripts': ['pallet_registry = fms_pallet_registry.registry:main']},
)
