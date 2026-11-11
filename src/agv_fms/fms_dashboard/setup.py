from setuptools import setup

setup(
    name='fms_dashboard',
    version='0.1.0',
    packages=['fms_dashboard'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/fms_dashboard']),
        ('share/fms_dashboard', ['package.xml']),
        ('share/fms_dashboard/static', ['static/index.html']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='rohith',
    maintainer_email='rohithmeti03@gmail.com',
    description='agv_fms web dashboard',
    license='Apache-2.0',
    entry_points={'console_scripts': ['dashboard = fms_dashboard.server:main']},
)
