from glob import glob

from setuptools import setup

package_name = 'mapf_gazebo'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name, package_name + '.scenario_tools', package_name + '.checks', package_name + '.runs',
              package_name + '.analysis'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/worlds', glob('worlds/*.world')),
        ('share/' + package_name + '/scenarios', glob('scenarios/*.json')),
        ('share/' + package_name + '/rviz', glob('rviz/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    entry_points={
        'console_scripts': [
            'check_7_0 = mapf_gazebo.checks.check_7_0:main',
            'check_7_1 = mapf_gazebo.checks.check_7_1:main',
            'run_7_2 = mapf_gazebo.runs.run_7_2:main',
            'plot_run = mapf_gazebo.analysis.plot_run:main',
            'run_7_3 = mapf_gazebo.runs.run_7_3:main',
            'run_7_4 = mapf_gazebo.runs.run_7_3:main',
            'run_batch = mapf_gazebo.runs.run_batch:main',
            'summarize_runs = mapf_gazebo.analysis.summarize_runs:main',
            'check_replan_input = mapf_gazebo.analysis.check_replan_input:main',
            'same_input_compare = mapf_gazebo.analysis.same_input_compare:main',
            'add_obstacle = mapf_gazebo.scenario_tools.add_obstacle:main',
            'make_scenario = mapf_gazebo.scenario_tools.make_scenario:main',
            'grid_to_world = mapf_gazebo.scenario_tools.grid_to_world:main',
            'draw_scenario = mapf_gazebo.scenario_tools.draw_scenario:main',
        ],
    },
)
