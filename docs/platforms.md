# Plataformas e sensores

O MVP roda com o iw_hub. O modelo USD fornece o raio das rodas e a distância entre elas. O nó de odometria usa essas medidas para estimar o movimento a partir do que foi lido nas juntas. O LiDAR frontal alimenta o SLAM e a câmera voltada para o piso identifica as placas ArUco.

Os pacotes em `src/` usam perfis YAML em `src/robot_fabric_description/platforms/`. O `carter_reference` descreve um Carter diferencial com LiDAR de até 12 m. O `carter_short_range` herda esse perfil e ajusta o alcance para 6 m, com limites menores de velocidade e de alcance nos mapas de custo.

No bringup desses pacotes, o argumento `platform` escolhe o perfil. O YAML reúne o modelo, os referenciais, os tópicos, a área ocupada pelo robô e os limites de movimento. O alcance do LiDAR também é configurado no sensor da cena.
