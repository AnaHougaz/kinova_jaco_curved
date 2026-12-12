
# 1. Inicialização do ambiente ROS + Gazebo

## TERMINAL 1 — Docker + Gazebo + RealSense

**1. Iniciar o container Docker:**

```bash
xhost +local:docker && docker start -ai kinova_hardware
```

**2. Compilar o workspace e iniciar a simulação:**

```bash
cd /root/catkin_ws && \
catkin_make && \
source devel/setup.bash && \
roslaunch jaco_sim jaco_realsense.launch
```

## TERMINAL 2 — MoveIt + Gazebo

**1. Acessar o container Docker:**

```bash
docker exec -it kinova_hardware bash
```

**2. Carregar o ambiente ROS e iniciar o MoveIt:**

```bash
source /opt/ros/noetic/setup.bash && \
source /root/catkin_ws/devel/setup.bash && \
roslaunch j2n6s300_moveit_config j2n6s300_gazebo_demo.launch
```

## TERMINAL 3 — Planning Scene

**1. Acessar o container Docker:**

```bash
docker exec -it kinova_hardware bash
```

**2. Configurar o tempo de simulação e iniciar a Planning Scene:**

```bash
source /opt/ros/noetic/setup.bash && \
source /root/catkin_ws/devel/setup.bash && \
rosparam set /use_sim_time true && \
rosrun jaco_sim planning_scene_lab.py
```

---

# 2. Atualização do Zotero e da documentação

Quando atualizar o Zotero ou os arquivos da pasta `docs/`, é necessário sincronizar as alterações com o GitHub.

Existem dois fluxos possíveis.

## Fluxo A — Publicar pela branch `main` (atual)

**Objetivo:** manter a branch `main` com a documentação atualizada e o código estável separado na branch de desenvolvimento.

### Etapas

**1. Salvar as alterações na branch atual**

```bash
git add .
git commit -m "docs: atualiza documentação e referências"
```

**2. Trocar para a branch `main`**

```bash
git switch main
```

**3. Atualizar a branch local**

```bash
git pull origin main
```

**4. Atualizar a documentação**

Copiar ou incorporar as alterações da pasta `docs/` na branch `main`.

**5. Publicar no GitHub**

```bash
git add docs/
git commit -m "docs: atualiza documentação"
git push origin main
```

**6. Retornar à branch de desenvolvimento**

```bash
git switch feat/med-detector-pytorch
```

### Vantagens e cuidados

- Mantém a `main` com o código estável e a documentação publicada.
- Permite desenvolver novas funcionalidades sem afetar a versão principal.
- Exige alternar entre branches.
- Antes de trocar de branch, é necessário salvar ou descartar as alterações pendentes.
- É importante evitar sobrescrever arquivos mais recentes da `main` ao copiar a documentação.