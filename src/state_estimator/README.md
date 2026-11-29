# state_estimator

Pacote ROS 2 em Python que lê `configurations.yaml`, assina o tópico
`sensor_data` do tipo `robot_interfaces/msg/SensorData` e aplica os offsets e
escalas de acelerômetro e giroscópio. Para o magnetômetro, aplica o modelo
`mc = W * (m - b)`: `mag_offset_x/y/z` definem o vetor `b`, e
`mag_soft_iron_matrix` define a matriz 3x3 `W`. Se a matriz não for informada,
o nó usa a calibração escalar antiga com `mag_scale`. A última amostra bruta e os
valores calibrados ficam disponíveis, respectivamente, em
`StateEstimatorNode.sensor_data` e `StateEstimatorNode.calibrated_sensor_data`.

O caminho de configuração pode ser alterado pelo parâmetro ROS
`configurations_file`. Se o arquivo ou algum campo for inválido, o nó informa o
erro e não processa as amostras até iniciar com uma configuração válida.

## Compilar e executar

Na raiz do workspace:

```bash
colcon build --packages-up-to state_estimator
source install/setup.bash
ros2 run state_estimator state_estimator
```
