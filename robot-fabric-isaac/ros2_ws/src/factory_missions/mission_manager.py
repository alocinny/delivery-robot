"""Operator survey and factory dispatch on the live SLAM map."""
import json
import math
import os
import queue
import sys
import threading

import cv2
import numpy as np
from geometry_msgs.msg import PointStamped

from core import Mission, Station, StationStore
import navigation as nav

store = StationStore(nav.run/"stations.json")

commands = queue.Queue()
clicked = None
areas = {}
visited = []
phase = "levantamento"


def read_terminal():
    for line in sys.stdin:
        commands.put(line.strip())
    commands.put("sair")


def select_point(msg):
    global clicked
    if msg.header.frame_id == "map":
        clicked = (msg.point.x, msg.point.y)
        nav.print("Ponto selecionado no RViz:", clicked)


def next_command():
    nav.command()
    while commands.empty():
        nav.state()
    return commands.get()


def free_point(point):
    info = nav.grid.info
    x = math.floor((point[0]-info.origin.position.x)/info.resolution)
    y = math.floor((point[1]-info.origin.position.y)/info.resolution)
    return (0 <= x < info.width and 0 <= y < info.height
            and nav.grid.data[y*info.width+x] == 0)


def explore():
    robot, sensor = nav.state()
    info = nav.grid.info
    grid = np.asarray(nav.grid.data).reshape(info.height, info.width)
    free = (grid == 0).astype(np.uint8)
    unknown = (grid < 0).astype(np.uint8)
    # Stand back from the frontier so the robot footprint fits in known space.
    clearance = cv2.distanceTransform(np.pad(free, 1), cv2.DIST_L2, 5)[1:-1,1:-1]*info.resolution
    frontier_distance = cv2.distanceTransform(1-unknown, cv2.DIST_L2, 5)*info.resolution
    rows, cols = np.where((clearance > .85) & (frontier_distance < 1.8))
    stride = max(1, round(.8/info.resolution))
    candidates = {}
    for r,c in zip(rows,cols):
        point = (info.origin.position.x+(c+.5)*info.resolution,
                 info.origin.position.y+(r+.5)*info.resolution)
        candidates.setdefault((r//stride,c//stride),point)
    for point in sorted(candidates.values(),key=lambda p: math.dist(robot[:2],p)):
        if math.dist(robot[:2],point)<1.3 or any(math.dist(p,point)<1. for p in visited):
            continue
        try:
            nav.route(robot[:2],point,sensor)
        except RuntimeError:
            continue
        visited.append(point)
        nav.navigate(point)
        return True
    nav.print("Sem nova fronteira acessivel nesta leitura.")


def survey_target(words):
    robot,_ = nav.state()
    if not words or words==["clique"]:
        if clicked is None:
            raise ValueError("Selecione Publish Point no RViz e clique no mapa.")
        return clicked
    if words==["aqui"]:
        return robot[:2]
    if len(words)==2:
        return tuple(float(v) for v in words)
    raise ValueError("Use clique, aqui ou x y em metros no mapa.")


def save():
    info = nav.grid.info
    grid = np.asarray(nav.grid.data).reshape(info.height,info.width)
    pixels = np.where(grid < 0,205,np.where(grid==0,254,0)).astype(np.uint8)
    if not cv2.imwrite(str(nav.run/"map.pgm"),np.flipud(pixels)):
        raise OSError("Falha ao salvar map.pgm")
    (nav.run/"map.yaml").write_text(f"image: map.pgm\nmode: trinary\nresolution: {info.resolution}\n"
        f"origin: [{info.origin.position.x}, {info.origin.position.y}, 0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n")
    (nav.run/"areas.json").write_text(json.dumps(areas,indent=2,ensure_ascii=False),encoding="utf-8")


def survey(words):
    global phase
    action,*args = words
    if action=="explorar":
        explore()
    elif action=="automatico":
        nav.print("Exploracao por fronteiras. Envie outro comando para interromper ao final do trecho.")
        while commands.empty() and explore():
            pass
    elif action=="ir":
        target=survey_target(args)
        if not free_point(target):
            raise ValueError("Destino fora do piso livre observado.")
        nav.navigate(target)
    elif action=="instalar" and len(args)==1:
        marker=int(args[0])
        if not 0<=marker<50:
            raise ValueError("ID deve estar entre 0 e 49.")
        nav.protocol("install",station=str(marker))
    elif action=="girar":
        last=nav.state()[0][2]
        rotation=0.
        start=nav.time.monotonic()
        try:
            while rotation<2*math.pi and nav.time.monotonic()-start<90:
                nav.command(0.,.55)
                yaw=nav.state()[0][2]
                rotation+=math.remainder(yaw-last,2*math.pi)
                last=yaw
        finally:
            nav.command()
    elif action=="cadastrar" and len(args)>=3:
        marker=int(args[0])
        if marker not in nav.observations:
            raise ValueError("ID ainda nao observado pela camera.")
        if args[1] not in ("aqui","clique"):
            raise ValueError("Escolha aqui ou clique para a area de parada.")
        target=survey_target([args[1]])
        if not free_point(target):
            raise ValueError("Escolha uma area livre no mapa.")
        estimate=np.median(nav.observations[marker],axis=0)
        if math.dist(target,estimate)>3:
            raise ValueError("Escolha uma area a ate 3 m do marcador observado.")
        robot,sensor=nav.state()
        nav.route(robot[:2],target,sensor)
        name=" ".join(args[2:])
        if name in areas or any(a["aruco"]==marker for a in areas.values()):
            raise ValueError("Nome ou marcador ja cadastrado.")
        store.register(Station(f"aruco_{marker}",*target,robot[2]))
        areas[name]={"aruco":marker,"centro":list(target),"raio_m":.45,"marcador_m":estimate.tolist()}
        nav.print("Area cadastrada:",name)
    elif action=="finalizar":
        if len(areas)<2:
            raise ValueError("Cadastre pelo menos duas areas.")
        save()
        phase="entregas"
        nav.print("Mapa salvo. Use entregar ORIGEM > DESTINO. Areas:",list(areas))
    else:
        raise ValueError("Comandos: explorar, girar, ir clique|x y, instalar ID, listar, cadastrar ID aqui|clique NOME, finalizar, sair.")


def delivery(line):
    if not line.startswith("entregar ") or ">" not in line:
        raise ValueError("Use entregar ORIGEM > DESTINO.")
    source,dest=(s.strip() for s in line[9:].split(">",1))
    if source==dest or source not in areas or dest not in areas:
        raise ValueError("Escolha duas areas cadastradas diferentes.")
    mission=Mission(*store.route(f"aruco_{areas[source]['aruco']}",f"aruco_{areas[dest]['aruco']}"))
    nav.navigate((mission.target.x,mission.target.y))
    mission.arrived()
    nav.print("Robo parado em",source,". Carregue o robo e digite carregado.")
    confirm("carregado")
    mission.confirm()
    try:
        nav.navigate((mission.target.x,mission.target.y),block=os.environ.get("FACTORY_BLOCK")=="1")
        nav.print("Robo parado em",dest,". Retire a carga e digite recebido.")
        mission.arrived()
        confirm("recebido")
        mission.confirm()
        nav.print("Entrega confirmada:",source,"->",dest)
    finally:
        if os.environ.get("FACTORY_BLOCK")=="1":
            nav.protocol("reset_block")


def confirm(expected):
    while True:
        value=next_command()
        if value==expected:
            return
        if value=="sair":
            raise SystemExit
        nav.print("Aguardando",expected)


def main():
    threading.Thread(target=read_terminal,daemon=True).start()
    nav.node.create_subscription(PointStamped,"/clicked_point",select_point,10)
    nav.state()
    nav.print("Levantamento iniciado. Use automatico, explorar, girar, ir clique|x y, instalar ID, listar, cadastrar ID aqui|clique NOME, finalizar ou sair.")
    while True:
        line=next_command()
        if line=="sair":
            return
        try:
            if line=="listar":
                nav.print("IDs vistos:",sorted(nav.observations),"Areas:",areas)
            elif phase=="levantamento" and line:
                survey(line.split())
            elif phase=="entregas":
                delivery(line)
        except (ValueError,RuntimeError) as exc:
            nav.command()
            nav.print("Operacao interrompida:",exc)


if __name__=="__main__":
    try:
        main()
    finally:
        nav.command()
        nav.node.destroy_node()
        nav.rclpy.shutdown()
