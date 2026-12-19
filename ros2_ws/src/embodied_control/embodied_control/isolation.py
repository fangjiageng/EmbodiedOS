"""只在进程内设置仿真隔离参数。"""

import os


def local_environment() -> dict[str, str]:
    domain = os.environ.get('ROS_DOMAIN_ID') or '97'
    if int(domain) == 0:
        raise ValueError('受控仿真需要非零的独立 ROS_DOMAIN_ID')
    return {'ROS_DOMAIN_ID': domain, 'ROS_AUTOMATIC_DISCOVERY_RANGE': 'LOCALHOST',
            'GZ_PARTITION': os.getenv('GZ_PARTITION') or f'embodied_{os.getuid()}_{domain}'}


def isolate() -> None:
    os.environ.pop('ROS_LOCALHOST_ONLY', None)
    os.environ.update(local_environment())
