from setuptools import setup

package_name = 'path_tools'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools', 'tf_transformations'],
    zip_safe=True,
    maintainer='soo',
    maintainer_email='kimsoo04172@gmail.com',
    description='Path recording from odometry and DB viewing in RViz',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'fix_path_debug = path_tools.fix_path_debug:main',
            # 예전 것들 유지
            # 'path_viewer = path_tools.path_viewer:main',

            # 새 DB 작성 노드
            'path_db_writer_20251119 = path_tools.path_making_bs:main',

            # 전체 DB 뷰어
            'path_db_viewer_20251119 = path_tools.db_read:main',

            # 세그먼트 색상 뷰어(나중에 만들면)
            'segment_viewer_20251119 = path_tools.segment_viewer_20251119:main',
        ],
    },
)