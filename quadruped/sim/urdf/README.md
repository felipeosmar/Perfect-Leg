# URDF — reuso em ROS 2 / Gazebo

`perfect_leg_quadruped.urdf` é gerado por `python -m sim.build_model`
a partir dos mesmos parâmetros do MJCF (`sim/config.py`): 13 links
(corpo + roll/coxa/canela × 4), 12 juntas revolutas com
`effort` = stall do SCS0009 (0,2256 N·m) e limites iguais aos da simulação.

Carregar (exemplos):

```bash
# conferir a árvore
check_urdf perfect_leg_quadruped.urdf
# ROS 2: publicar o modelo
ros2 run robot_state_publisher robot_state_publisher --ros-args \
  -p robot_description:="$(cat perfect_leg_quadruped.urdf)"
# Gazebo (gz sim): inserir o modelo
gz service -s /world/default/create --reqtype gz.msgs.EntityFactory \
  --reptype gz.msgs.Boolean --timeout 2000 \
  --req 'sdf_filename: "perfect_leg_quadruped.urdf", name: "quad"'
```

Limitações: geometrias são cilindros/caixa (sem as malhas reais da perna),
sem sensores nem plugin de controle — o controlador de referência é o
de `sim/controller.py` (IK + trote), portável para um nó ROS 2 que
publique posições nas 12 juntas.
