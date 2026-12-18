import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterFile, ParameterValue


def generate_launch_description():
    share = get_package_share_directory('rcpt_bringup')
    params = os.path.join(share, 'config', 'pipeline.yaml')
    map_file = LaunchConfiguration('map_file')
    common = {'map_file': map_file}

    def robot_is(name):
        return IfCondition(PythonExpression(["'", LaunchConfiguration('robot'), f"' == '{name}'"]))

    site = LaunchConfiguration('site_params')

    def node(pkg, exe, name, extra=None, condition=None):
        return Node(package=pkg, executable=exe, name=name, output='screen', condition=condition,
                    parameters=[params, ParameterFile(site, allow_substs=False), {**common, **(extra or {})}])

    return LaunchDescription([
        DeclareLaunchArgument('map_file', default_value=os.path.join(share, 'maps', 'example_floor.yaml')),
        DeclareLaunchArgument('site_params', default_value=os.path.join(share, 'config', 'site_example.yaml'),
                              description='per-site parameters over pipeline.yaml (escort places, origin)'),
        DeclareLaunchArgument('nlu_backend', default_value='rule', description='rule | llama_server | llama_letters | llama_cached | llama_generic (`make demo` sets it)'),
        DeclareLaunchArgument('llama_url', default_value='http://127.0.0.1:8080',
                              description='llama-server for the llama_* NLU backends (`make demo ROBOT=orin`: the Orin\'s)'),
        DeclareLaunchArgument('use_audio', default_value='false',
                              description='start mic capture; otherwise type input on /asr/typed'),
        DeclareLaunchArgument('audio_source', default_value='sounddevice',
                              description='sounddevice (this machine\'s mic) | g1_multicast (the G1\'s mic, on the Orin)'),
        DeclareLaunchArgument('asr_url', default_value='http://127.0.0.1:8081', description='nemo_server for asr_backend nemo_server'),
        DeclareLaunchArgument('asr_backend', default_value='none',
                              description='none | faster_whisper | nemo_server (needs `make asr`)'),
        DeclareLaunchArgument('tts_backend', default_value='log',
                              description='log | tts_server (speaks eu/es; needs `make tts`; ahotts_server = old name)'),
        DeclareLaunchArgument('tts_url', default_value='http://127.0.0.1:8083', description='`make tts` server for tts_backend tts_server'),
        DeclareLaunchArgument('tts_output', default_value='local',
                              description="local (this machine's speaker) | g1 (the G1's speaker; laptop only)"),
        DeclareLaunchArgument('tts_gain', default_value='1.0',
                              description='software gain on the TTS audio (2.0 = +6 dB, soft-limited near full scale)'),
        DeclareLaunchArgument('tts_volume', default_value='-1',
                              description="tts_output g1: the G1 speaker's volume 0-100 at start (-1 = leave it)"),
        DeclareLaunchArgument('robot', default_value='mock',
                              description='mock (fake walk) | nav2 (escort via navigate_to_pose) | alpamayo (Alpamayo2-Edge-Robotics visual escort) | none'),
        DeclareLaunchArgument('alpamayo_model', default_value=os.environ.get('RCPT_ALPAMAYO_MODEL', 'nvidia/Alpamayo2-Edge-Robotics'),
                              description='HuggingFace model id or local checkpoint path for robot:=alpamayo'),
        DeclareLaunchArgument('alpamayo_url', default_value=os.environ.get('RCPT_ALPAMAYO_URL', ''),
                              description='optional HTTP inference server URL (scripts/alpamayo_server.py) for robot:=alpamayo'),
        DeclareLaunchArgument('alpamayo_device', default_value=os.environ.get('RCPT_ALPAMAYO_DEVICE', 'auto')),
        DeclareLaunchArgument('alpamayo_dtype', default_value=os.environ.get('RCPT_ALPAMAYO_DTYPE', 'bfloat16')),
        DeclareLaunchArgument('alpamayo_safety', default_value='false',
                              description='when true with robot:=alpamayo, route through collision_monitor (/cmd_vel) and enable people_tracker'),
        DeclareLaunchArgument('telemetry', default_value='true'),
        DeclareLaunchArgument('llm_api_url', default_value='https://api.openai.com/v1',
                              description='chat API of the conversation and knowledge nodes (on the Orin: the laptop\'s '
                                          'key-adding proxy, scripts/orin.sh proxy -> http://127.0.0.1:8099/v1)'),
        DeclareLaunchArgument('conversation_url', default_value=LaunchConfiguration('llm_api_url'),
                              description='chat API of the conversation node only (default llm_api_url); the raw '
                                          'Latxa on the Orin: scripts/orin.sh llm -> http://192.168.123.164:8080/v1 '
                                          '(with conversation_slot:=1)'),
        DeclareLaunchArgument('conversation_slot', default_value='-1',
                              description='llama-server slot for the conversation (id_slot; < 0 = not sent): 1 on the '
                                          "Orin's single server, whose slot 0 is the NLU's"),
        DeclareLaunchArgument('conversation_temperature', default_value='-1.0',
                              description='< 0 = not sent; 0.2 for the local Latxa (eval/conversation_bench.py)'),
        DeclareLaunchArgument('conversation_language_hint', default_value='false',
                              description="name the visitor's language tag in the prompt (local Latxa: true)"),
        DeclareLaunchArgument('conversation_backend', default_value='cloud',
                              description='cloud (conversation_url) | local (conversation_local_url); live: demo /llm cloud|local'),
        DeclareLaunchArgument('conversation_local_url', default_value='',
                              description="the local model for conversation_backend local: the raw Latxa on the Orin's "
                                          'llama-server (http://192.168.123.164:8080/v1, its slot 1, temperature 0.2, '
                                          'language hint; make demo sets it when the NLU runs there); empty = none'),
        DeclareLaunchArgument('robot_name', default_value='Itziar',
                              description='what the robot calls itself (greeting, LLM prompt; the NLU strips it as a vocative) '
                                          'and, with "robot", the wake words (matched loosely: the ASR writes Itziar as '
                                          '"izcia", "y ziar", ...)'),
        DeclareLaunchArgument('conversation', default_value='false',
                              description='hand what the FSM can only answer with a fixed phrase to the LLM '
                                          '(rcpt_conversation; demo: /llm)'),
        node('rcpt_audio_in', 'audio_in_node', 'audio_in', {'source': LaunchConfiguration('audio_source')}, condition=IfCondition(LaunchConfiguration('use_audio'))),
        node('rcpt_asr', 'asr_node', 'asr', {'backend': LaunchConfiguration('asr_backend'),
                                             'url': LaunchConfiguration('asr_url'),
                                             # "robot" and the name, each matched loosely (name_match.py)
                                             'wake_words': ['robot,', LaunchConfiguration('robot_name')]}),
        node('rcpt_nlu', 'nlu_node', 'nlu', {'backend': LaunchConfiguration('nlu_backend'),
                                               'robot_name': LaunchConfiguration('robot_name'),
                                               'llama_url': LaunchConfiguration('llama_url')}),
        node('rcpt_safety', 'safety_node', 'safety'),
        node('rcpt_dialogue', 'dialogue_node', 'dialogue', {'conversation': LaunchConfiguration('conversation'),
                                                             'robot_name': LaunchConfiguration('robot_name')}),
        node('rcpt_conversation', 'conversation_node', 'conversation', {'base_url': LaunchConfiguration('conversation_url'),
                                                                         'robot_name': LaunchConfiguration('robot_name'),
                                                                         'temperature': LaunchConfiguration('conversation_temperature'),
                                                                         'llama_slot': LaunchConfiguration('conversation_slot'),
                                                                         'language_hint': LaunchConfiguration('conversation_language_hint'),
                                                                         'backend': LaunchConfiguration('conversation_backend'),
                                                                         'local_url': LaunchConfiguration('conversation_local_url')}),
        node('rcpt_tts', 'tts_node', 'tts', {'backend': LaunchConfiguration('tts_backend'),
                                             'url': LaunchConfiguration('tts_url'),
                                             'output': LaunchConfiguration('tts_output'),
                                             'gain': ParameterValue(LaunchConfiguration('tts_gain'), value_type=float),
                                             'g1_volume': ParameterValue(LaunchConfiguration('tts_volume'),
                                                                         value_type=int)}),
        node('rcpt_knowledge', 'knowledge_node', 'knowledge', {'base_url': LaunchConfiguration('llm_api_url')}),
        node('rcpt_routing', 'routing_node', 'routing'),
        node('rcpt_robot_interface', 'mock_robot_node', 'mock_robot', condition=robot_is('mock')),
        node('rcpt_robot_interface', 'nav2_escort_node', 'nav2_escort', condition=robot_is('nav2')),
        node('rcpt_robot_interface', 'alpamayo_escort_node', 'alpamayo_escort', {
            'model_id': LaunchConfiguration('alpamayo_model'),
            'server_url': LaunchConfiguration('alpamayo_url'),
            'device': LaunchConfiguration('alpamayo_device'),
            'dtype': LaunchConfiguration('alpamayo_dtype'),
            'cmd_vel_topic': PythonExpression(["'/cmd_vel' if '", LaunchConfiguration('alpamayo_safety'), "' == 'true' else '/cmd_vel_safe'"]),
        }, condition=robot_is('alpamayo')),
        # tracks people from /scan; enabled for nav2 and optionally for alpamayo when alpamayo_safety:=true
        node('rcpt_robot_interface', 'people_tracker_node', 'people_tracker',
             condition=IfCondition(PythonExpression([
                 "'", LaunchConfiguration('robot'), "' == 'nav2' or ('",
                 LaunchConfiguration('robot'), "' == 'alpamayo' and '",
                 LaunchConfiguration('alpamayo_safety'), "' == 'true')"
             ]))),
        node('rcpt_telemetry', 'telemetry_node', 'telemetry', condition=IfCondition(LaunchConfiguration('telemetry'))),
        # RAM, swap and CPU per process (llama-server, pocket_server, nemo_server, ...) as telemetry/event
        node('rcpt_telemetry', 'resource_monitor', 'resource_monitor',
             condition=IfCondition(LaunchConfiguration('telemetry'))),
    ])
