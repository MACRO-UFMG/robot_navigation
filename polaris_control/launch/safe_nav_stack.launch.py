import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _launch_setup(context, *args, **kwargs):

    # ===================================================================
    # Obter caminhos de pacotes e arquivos de configuração
    # ===================================================================

    # Params file selecionável via launch arg (ex.: scout_params.yaml,
    # pioneer_params.yaml). Só o vector_field_controller usa este arquivo.
    params_file = LaunchConfiguration('params_file').perform(context)

    # $(find-pkg-share polaris_control)
    polaris_control_share = get_package_share_directory('polaris_control')
    polaris_planning_share = get_package_share_directory('polaris_planning')
    
    # Caminho para o arquivo RViz
    rviz_config_file = os.path.join(
        polaris_control_share, 'config', 'demo_rviz.rviz'
    )
    
    # Caminho para o arquivo de parâmetros do detector de obstáculos
    # $(find-pkg-share polaris_control)/config/closest_obstacle_detector_params.yaml
    detector_params_file = os.path.join(
        polaris_control_share, 'config', 'closest_obstacle_detector_params_2.yaml'
    )

    param_controller_file = os.path.join(polaris_control_share, 'config', params_file)
    planner_params_file = os.path.join(polaris_planning_share, 'config', 'path_from_points.yaml')

    # ===================================================================
    # Definições dos Nós
    # ===================================================================

    # --- Nó do RViz ---
    # <node pkg="rviz2" exec="rviz2" name="rviz" ...>
    #     <param name="use_sim_time" value="false"/>
    # </node>
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz',
        output='screen',
        arguments=['-d', rviz_config_file],
        parameters=[{'use_sim_time': False}]
    )

    # --- Nó do Controlador (Vector Field) ---
    # <node pkg="polaris_control" exec="vector_field_controller" ...>
    controller_node = Node(
        package='polaris_control',
        executable='vector_field_controller',
        name='controller',
        output='screen',
        parameters=[param_controller_file]
    )

    # --- Nó do Planejador ---
    # <node pkg="polaris_planning" exec="path_from_points" ...>
    planner_node = Node(
        package='polaris_planning',
        executable='path_from_points',
        name='planner',
        output='screen',
        parameters=[planner_params_file]
    )

    # --- PERCEPTION - LaserScan Obstacle Detector ---
    # <node pkg="polaris_control" exec="closest_obstacle_detector" ...>
    #     <param from=".../closest_obstacle_detector_params.yaml"/>
    # </node>
    closest_obstacle_detector_node = Node(
        package='polaris_control',
        executable='closest_obstacle_detector_2',
        name='closest_obstacle_detector',
        output='screen',
        # É assim que se carrega um arquivo de parâmetros YAML em Python
        parameters=[detector_params_file] 
    )

    # --- Nó do Simulador (Comentado) ---
    # <node pkg="polaris_control" exec="robot_simulator.py" ...>
    # robot_sim_node = Node(
    #     package='polaris_control',
    #     executable='robot_simulator.py',
    #     name='robot_sim',
    #     output='screen'
    # )

    # --- Publicador de TF Estática 1 (scout_mini/base_link -> fast_lio/base_link) ---
    # <node pkg="tf2_ros" exec="static_transform_publisher" ...>
    static_tf_map_to_odom = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_map_to_odom_publisher',
        # Note que 'args' no XML é uma string única, 
        # mas 'arguments' no Python é uma lista de strings
        arguments=['0', '0', '0', '0', '0', '0', 'map', 'odom']
    )

    # static_tf_map_to_camera_init = Node(
    #     package='tf2_ros',
    #     executable='static_transform_publisher',
    #     name='static_map_to_camera_init_publisher',
    #     # Note que 'args' no XML é uma string única, 
    #     # mas 'arguments' no Python é uma lista de strings
    #     arguments=['0', '0', '0', '0', '0', '0', 'map', 'camera_init']
    # )

    #tf from body to livox_frame
    # 'body' is the MID360's own IMU frame, so it is bolted to the lidar and
    # tilts with it. The only thing between body and livox_frame is the
    # IMU->lidar extrinsic, which does NOT change when the sensor is re-mounted:
    # extrinsic_T / extrinsic_R from config/mid360_mod.yaml (rotation identity).
    # The 45 deg mount tilt is already reported by fast_lio through
    # camera_init -> body; repeating it here would put livox_frame at 90 deg.
    # Parent must stay 'body': amcl publishes map -> camera_init
    # (odom_frame_id: camera_init) and uses body as base_frame_id, so this
    # static tf is what attaches /scan (livox_frame) to that chain.
    static_tf_body_to_livox_frame = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_body_to_livox_frame_publisher',
        arguments=['--x', '-0.011', '--y', '-0.02329', '--z', '0.04412',
                   '--yaw', '0.0', '--pitch', '0.0', '--roll', '0.0',
                   '--frame-id', 'body', '--child-frame-id', 'livox_frame']
    )

    static_tf_livox_frame_to_camera_frame = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_livox_frame_to_camera_frame_publisher',
        # Note que 'args' no XML é uma string única,
        # mas 'arguments' no Python é uma lista de strings
        # Camera is 32 cm above the Livox frame.
        arguments=['0', '0', '0.32', '0', '0', '0', 'livox_frame', 'camera_link']
    )

    # --- Outros TFs Estáticos (Comentados) ---
    # <node pkg="tf2_ros" ... args="0 0 0 0 0 0 world map" />
    # static_tf_world_to_map = Node(
    #     package='tf2_ros',
    #     executable='static_transform_publisher',
    #     name='static_tf_world_to_map',
    #     arguments=['0', '0', '0', '0', '0', '0', 'world', 'map']
    # )
    
    # <node pkg="tf2_ros" ... args="0 0 0 0 0 0 base_link fast_lio/base_link" />
    # static_tf_base_to_fastlio = Node(
    #     package='tf2_ros',
    #     executable='static_transform_publisher',
    #     name='static_tf_base_to_fastlio',
    #     arguments=['0', '0', '0', '0', '0', '0', 'base_link', 'fast_lio/base_link']
    # )

    # --- Nó 'vector_follower' (Comentado) ---
    # <node pkg="polaris_control" exec="vector_follower_node" ...>
    # vector_follower_node = Node(
    #     package='polaris_control',
    #     executable='vector_follower_node',
    #     name='vector_follower',
    #     output='screen'
    # )

    # ===================================================================
    # Retorna os nós a serem lançados
    # ===================================================================
    return [
        rviz_node,
        controller_node,
        planner_node,
        closest_obstacle_detector_node,
        static_tf_map_to_odom,
        static_tf_body_to_livox_frame,
        static_tf_livox_frame_to_camera_frame,
        # Descomente as linhas abaixo se quiser adicionar os nós comentados
        # robot_sim_node,
        # static_tf_world_to_map,
        # static_tf_base_to_fastlio,
        # vector_follower_node,
    ]


def generate_launch_description():

    declare_params_file = DeclareLaunchArgument(
        'params_file',
        default_value='scout_params.yaml',
        description='Controller params YAML filename under polaris_control/config/',
    )

    return LaunchDescription([
        declare_params_file,
        OpaqueFunction(function=_launch_setup),
    ])
