### 1. Preparar o ambiente (uma vez)

```
scripts/docker_run.sh
```

```
scripts/setup_venv.sh && source .venv/bin/activate
```

```
pytest -m "not slow"
```

### 2. Terminal 1 — Gazebo

```
cd ~/projects/LaR/med_label_nbv_vlm
```

```
scripts/docker_run.sh
```

No container já aberto:

```
roslaunch label_nbv_sim gazebo.launch occlusion:=partial distractors:=2 seed:=3
```

### 3. Terminal 2 — MoveIt + RViz

```
docker exec -it label_nbv bash
```

```
roslaunch label_nbv_sim moveit.launch
```

### 4. Terminal 3 — Executar episódio

```
docker exec -it label_nbv bash
```

```
source .venv/bin/activate
```

```
python node.py --backend ros --mode hybrid_vlm_nbv --occlusion partial --distractors 2 --seed 3 --exp-id gz_teste2 --verbose
```

### 5. Terminal 4 — Acompanhar o log

```
cd ~/projects/LaR/med_label_nbv_vlm
```

```
tail -f logs/gz_teste2/*/*/*/run.log
```