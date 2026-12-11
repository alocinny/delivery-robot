#!/usr/bin/env python3
"""Terminal for commissioning stations and operating one delivery at a time."""
import argparse
from math import atan2, cos, sin
from pathlib import Path
import select
import subprocess
import sys
from threading import Thread
from time import monotonic, sleep

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger
from tf2_ros import Buffer, TransformException, TransformListener

from robot_fabric_interfaces.action import Deliver
from robot_fabric_interfaces.srv import ListStations, RegisterStation


LABELS = {
    'to_pickup': 'Indo para a coleta',
    'waiting_pickup': 'Coloque a carga e digite c para confirmar',
    'to_dropoff': 'Transportando para o destino',
    'waiting_dropoff': 'Retire a carga e digite r para confirmar',
    'succeeded': 'Entrega concluída',
    'failed': 'Entrega interrompida',
    'canceled': 'Entrega cancelada',
}


def wait(future, timeout=8):
    deadline = monotonic() + timeout
    while not future.done():
        if monotonic() >= deadline:
            raise RuntimeError('Resposta ROS não chegou no prazo. Confira o estado antes de repetir.')
        sleep(0.03)
    return future.result()


class Operator(Node):
    def __init__(self, mapping_clock=None):
        self.mapping_clock = mapping_clock
        super().__init__('delivery_operator')
        self.status = ('', 0.0)
        self.odometry = (None, 0.0)
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.create_subscription(String, '/robot/motion_status',
                                 lambda msg: setattr(self, 'status', (msg.data, monotonic())), 1)
        self.create_subscription(Odometry, '/odom',
                                 lambda msg: setattr(self, 'odometry', (msg, monotonic())),
                                 qos_profile_sensor_data)
        self.enable = self.create_client(SetBool, '/robot/enable_motion')
        self.stations = self.create_client(ListStations, '/stations/list')
        self.register = self.create_client(RegisterStation, '/stations/register')
        self.pickup = self.create_client(Trigger, '/delivery/confirm_pickup')
        self.dropoff = self.create_client(Trigger, '/delivery/confirm_dropoff')
        self.action = ActionClient(self, Deliver, '/deliver')
        self.pending = self.goal = self.result = None
        self.last_feedback = None
        if self.mapping_clock:
            self.explore_start = self.create_client(Trigger, '/exploration/start')
            self.explore_stop = self.create_client(Trigger, '/exploration/stop')
            self.create_subscription(String, '/exploration/status', self.exploration_feedback, 10)

    def exploration_feedback(self, msg):
        print('\n' + msg.data, flush=True)

    def exploration(self, start):
        response = self.service(self.explore_start if start else self.explore_stop, Trigger.Request())
        print(response.message, flush=True)
        return response.success

    def block(self):
        self.motion(False)
        if self.mapping_clock:
            self.exploration(False)

    def service(self, client, request):
        if not client.wait_for_service(timeout_sec=2):
            raise RuntimeError(f'Serviço indisponível: {client.srv_name}')
        return wait(client.call_async(request))

    def motion(self, enabled):
        response = self.service(self.enable, SetBool.Request(data=enabled))
        print(response.message, flush=True)
        return response.success

    def report_status(self):
        state, received = self.status
        if monotonic() - received > 0.5:
            print('Sem diagnóstico recente da base.')
        else:
            print('Movimento habilitado' if state == 'ready' else state.removeprefix('blocked: '))

    def list_stations(self):
        response = self.service(self.stations, ListStations.Request())
        for number, name in enumerate(response.names, 1):
            pose = response.poses[number - 1].pose.position
            print(f'{number}. {name} ({pose.x:.2f}, {pose.y:.2f})')
        if not response.names:
            print('Nenhuma estação cadastrada para este mapa.')
        return response.names

    def capture(self):
        name = input('Nome da estação: ').strip()
        if not name:
            return
        names = self.service(self.stations, ListStations.Request()).names
        if name in names and input(f'Substituir a pose de {name}? [s/N] ').lower() != 's':
            return
        odom, received = self.odometry
        if odom is None or monotonic() - received > 0.5:
            raise RuntimeError('Aguardando odometria recente')
        twist = odom.twist.twist
        if not (abs(twist.linear.x) < 0.02 and abs(twist.angular.z) < 0.03):
            raise RuntimeError('Pare o robô antes de cadastrar')
        stamp = Time.from_msg(odom.header.stamp) - Duration(seconds=0.2)
        if stamp.nanoseconds <= 0:
            raise RuntimeError('Aguardando histórico de localização')
        transform = self.tf.lookup_transform('map', 'base_link', stamp).transform
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp = stamp.to_msg()
        pose.pose.position.x, pose.pose.position.y = transform.translation.x, transform.translation.y
        # Capture yaw only, even if a real base has small roll or pitch.
        q = transform.rotation
        yaw = atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))
        pose.pose.orientation.z, pose.pose.orientation.w = sin(yaw/2), cos(yaw/2)
        response = self.service(self.register, RegisterStation.Request(name=name, pose=pose))
        print(response.message)

    def feedback(self, msg):
        state = msg.feedback.state
        if state != self.last_feedback:
            self.last_feedback = state
            print('\n' + LABELS.get(state, state), flush=True)

    def deliver(self):
        if self.pending is not None or self.goal is not None:
            raise RuntimeError('Já existe uma entrega em acompanhamento')
        names = self.list_stations()
        if len(names) < 2:
            return
        start, end = (int(value) for value in input('Números da origem e do destino (ex. 1 2): ').split())
        if not (1 <= start <= len(names) and 1 <= end <= len(names) and start != end):
            raise ValueError('Escolha dois números diferentes da lista')
        source, destination = names[start - 1], names[end - 1]
        if input(f'Iniciar {source} → {destination}? [s/N] ').lower() != 's':
            return
        if not self.action.wait_for_server(timeout_sec=2):
            raise RuntimeError('Gerenciador de entregas indisponível')
        self.last_feedback = None
        self.pending = self.action.send_goal_async(
            Deliver.Goal(source=source, destination=destination), feedback_callback=self.feedback)

    def update(self):
        if self.pending is not None and self.pending.done():
            future, self.pending = self.pending, None
            handle = future.result()
            if not handle.accepted:
                print('Entrega recusada. Confira habilitação, estações e Nav2.', flush=True)
                return
            self.goal, self.result = handle, handle.get_result_async()
        if self.result is not None and self.result.done():
            future, self.goal, self.result = self.result, None, None
            print(future.result().result.message, flush=True)

    def cancel(self):
        if self.pending is not None:
            wait(self.pending)
        self.update()
        if self.goal is None:
            print('Nenhuma entrega ativa nesta sessão.')
            return
        wait(self.goal.cancel_goal_async())
        wait(self.result, timeout=30)
        self.update()

    def teleop(self):
        if self.mapping_clock and not self.exploration(False):
            return
        try:
            subprocess.run(['ros2', 'run', 'teleop_twist_keyboard', 'teleop_twist_keyboard',
                            '--ros-args', '-p', 'stamped:=false', '-p', 'speed:=0.12',
                            '-p', 'turn:=0.35', '-r', 'cmd_vel:=/cmd_vel_teleop'], check=True)
        except KeyboardInterrupt:
            return

    def save_map(self):
        prefix = input('Prefixo para salvar o mapa, sem extensão: ').strip()
        if prefix and self.motion(False):
            try:
                self.exploration(False)
            except RuntimeError as error:
                print(f'Movimento bloqueado. Exportando o último mapa disponível ({error}).')
            script = Path(__file__).with_name('save_map.py')
            subprocess.run([sys.executable, str(script), prefix, '--use-sim-time',
                            'false' if self.mapping_clock == 'hardware' else 'true'], check=True)

    def run(self):
        print('Delivery Robot')
        print('e habilitar  |  b bloquear  |  s diagnóstico  |  q sair')
        commands = {'e': lambda: self.motion(True), 'b': self.block, 's': self.report_status}
        if self.mapping_clock:
            print('Modo mapeamento. Salve o mapa e abra o modo operation para cadastrar estações.')
            print('a explorar  |  p parar exploração  |  m teleoperação  |  v salvar mapa')
            commands.update({'a': lambda: self.exploration(True), 'p': lambda: self.exploration(False),
                             'm': self.teleop, 'v': self.save_map})
        else:
            print('Modo operação. Informe a pose inicial no RViz antes de cadastrar.')
            print('l estações  |  g gravar pose  |  d entregar  |  c carga colocada  |  r carga retirada  |  x cancelar')
            commands.update({
                'l': self.list_stations, 'g': self.capture, 'd': self.deliver,
                'c': lambda: print(self.service(self.pickup, Trigger.Request()).message),
                'r': lambda: print(self.service(self.dropoff, Trigger.Request()).message),
                'x': self.cancel,
            })
        while True:
            self.update()
            print('> ', end='', flush=True)
            while sys.platform != 'win32' and sys.stdin.isatty() and not select.select([sys.stdin], [], [], 0.2)[0]:
                self.update()
            command = input().strip().lower()
            self.update()
            if command == 'q':
                return
            if command in commands:
                try:
                    commands[command]()
                except (RuntimeError, ValueError, TransformException, subprocess.SubprocessError) as error:
                    print(error)
            elif self.mapping_clock and command in {'l', 'g', 'd', 'c', 'r', 'x'}:
                print('Disponível no modo operation. Use v para salvar o mapa e q para sair.')
            elif command:
                print('Comando desconhecido.')


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--mapping-clock', choices=('sim', 'hardware'))
    args = parser.parse_args()
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    operator = Operator(args.mapping_clock)
    executor = SingleThreadedExecutor()
    executor.add_node(operator)
    thread = Thread(target=executor.spin, daemon=True)
    thread.start()
    try:
        operator.run()
    except (KeyboardInterrupt, EOFError):
        pass
    finally:
        try:
            operator.block()
        except RuntimeError as error:
            print(error)
        if operator.pending is not None or operator.goal is not None:
            try:
                operator.cancel()
            except RuntimeError as error:
                print(error)
        executor.shutdown()
        thread.join()
        operator.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
