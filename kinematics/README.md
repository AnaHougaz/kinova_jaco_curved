# Cinemática Direta (Forward Kinematics) — Kinova Jaco

Este módulo implementa a **cinemática direta (Forward Kinematics — FK)** do manipulador robótico Kinova Jaco de 6 graus de liberdade (6-DOF), utilizando a convenção de Denavit-Hartenberg (DH) clássica.

A implementação é organizada em dois arquivos Python:

- `parameters.py`: definição dos parâmetros geométricos e constantes físicas do manipulador.
- `dh_classic.py`: implementação das matrizes de transformação DH, conversão dos ângulos das juntas e cálculo da cinemática direta.

## 1. Estrutura dos Arquivos

```text
kinova_jaco/
│
├── parameters.py
├── dh_classic.py
└── README.md
```

## 2. Arquivo `parameters.py`

Centraliza os parâmetros geométricos utilizados na modelagem cinemática do Kinova Jaco.

### 2.1. Parâmetros geométricos

Os parâmetros são definidos em metros:

| Parâmetro | Valor (m) | Descrição |
|---|---:|---|
| `D1` | 0.2755 | Dimensão geométrica associada à primeira junta |
| `D2` | 0.4100 | Dimensão geométrica associada à segunda junta |
| `D3` | 0.2073 | Dimensão geométrica do braço |
| `D4` | 0.0741 | Dimensão geométrica do punho |
| `D5` | 0.0741 | Dimensão geométrica do punho |
| `D6` | 0.1600 | Dimensão geométrica final do manipulador |
| `e2` | 0.0098 | Offset geométrico utilizado na tabela DH |

### 2.2. Parâmetros auxiliares

Além das dimensões principais, o arquivo define constantes utilizadas na construção da geometria do punho:

```python
WRIST_LENGTH = D3 + D4
```

O ângulo auxiliar `aa` corresponde a 30 graus, convertido para radianos:

```python
aa = (30.0 * np.pi) / 180.0
```

Também são calculados:

```python
sa = np.sin(aa)
s2a = np.sin(2 * aa)
```

A partir desses valores, são determinados os parâmetros geométricos auxiliares:

```python
d4b = D3 + (sa / s2a) * D4

d5b = (sa / s2a) * D4 + (sa / s2a) * D5

d6b = (sa / s2a) * D5 + D6
```

Esses parâmetros são utilizados na construção da tabela DH do manipulador.

---

## 3. Arquivo `dh_classic.py`

Implementa a cinemática direta utilizando a convenção DH clássica.

O processamento envolve quatro etapas principais:

1. Definição da tabela DH.
2. Conversão dos ângulos físicos para os ângulos utilizados no modelo DH.
3. Construção das matrizes de transformação homogênea.
4. Multiplicação sequencial das transformações para obter a pose do efetuador final.

### 3.1. Tabela de Denavit-Hartenberg

A tabela DH é definida por quatro parâmetros para cada junta:

| Parâmetro | Descrição |
|---|---|
| `θ (theta)` | Ângulo de rotação da junta em torno do eixo Z anterior. |
| `d` | Deslocamento ao longo do eixo Z anterior. |
| `a` | Deslocamento ao longo do eixo X da junta. |
| `α (alpha)` | Ângulo de torção entre os eixos Z consecutivos. |

Na implementação, os parâmetros fixos são armazenados na lista `DH`, enquanto os ângulos das juntas são fornecidos separadamente.

```python
DH = [
    (np.pi/2, 0,  D1),
    (np.pi,   D2, 0),
    (np.pi/2, 0, -e2),
    (2*aa,    0, -d4b),
    (2*aa,    0, -d5b),
    (np.pi,   0, -d6b),
]
```

Cada tupla representa:

```python
(alpha, a, d)
```

O ângulo variável `theta` é obtido a partir da posição de cada junta após a conversão para o sistema DH.

### 3.2. Matriz de Transformação Homogênea

A função `A(alpha, a, d, theta)` constrói a matriz de transformação homogênea 4×4 correspondente a uma junta.

```python
def A(alpha, a, d, theta):
    c, s = np.cos(theta), np.sin(theta)
    ca, sa = np.cos(alpha), np.sin(alpha)

    return np.array([
        [c, -s*ca,  s*sa, a*c],
        [s,  c*ca, -c*sa, a*s],
        [0,  sa,    ca,   d],
        [0,  0,     0,    1]
    ])
```

A matriz combina a rotação e a translação entre dois referenciais consecutivos.

Sua estrutura geral é:

\[
T =
\begin{bmatrix}
R_{3\times3} & P_{3\times1}\\
0\ 0\ 0 & 1
\end{bmatrix}
\]

Onde:

- \(R\): matriz de rotação 3×3.
- \(P\): vetor de posição 3×1.
- A última linha mantém a representação em coordenadas homogêneas.

### 3.3. Conversão dos Ângulos Físicos para DH

A função `physical_to_dh(q_physical)` realiza a conversão dos ângulos físicos das juntas para os ângulos utilizados na formulação DH.

Essa conversão considera os offsets e as inversões de sinal definidos no modelo do Kinova Gen2, conforme as relações indicadas no manual do fabricante.

```python
def physical_to_dh(q_physical):
    q1, q2, q3, q4, q5, q6 = q_physical

    return [
        -q1,
        q2 - np.pi/2,
        q3 + np.pi/2,
        q4,
        q5 - np.pi,
        q6 + np.pi/2,
    ]
```

As relações implementadas são:

| Junta | Conversão |
|---|---|
| 1 | \(\theta_1=-q_1\) |
| 2 | \(\theta_2=q_2-\pi/2\) |
| 3 | \(\theta_3=q_3+\pi/2\) |
| 4 | \(\theta_4=q_4\) |
| 5 | \(\theta_5=q_5-\pi\) |
| 6 | \(\theta_6=q_6+\pi/2\) |

Onde:

- \(q_i\): ângulo físico da junta.
- \(\theta_i\): ângulo correspondente na formulação DH.

**Importante:** os ângulos devem estar em radianos.

### 3.4. Cinemática Direta Clássica

A função `forward_kinematics_classic(q_physical)` calcula a transformação resultante entre o referencial DH inicial e o efetuador final.

Inicialmente, os ângulos físicos são convertidos para o sistema DH:

```python
q_dh = physical_to_dh(q_physical)
```

Em seguida, a transformação é inicializada com a matriz identidade:

```python
T = np.eye(4)
```

As seis matrizes de transformação são multiplicadas sequencialmente:

```python
for (alpha, a, d), theta in zip(DH, q_dh):
    T = T @ A(alpha, a, d, theta)
```

Matematicamente:

\[
T_0^6 =
A_1 A_2 A_3 A_4 A_5 A_6
\]

O resultado é uma matriz homogênea 4×4 que representa a orientação e a posição do efetuador final no referencial DH inicial.

```python
return T
```

---

## 4. Transformação entre a Base ROS e o Referencial DH

O arquivo também contém a função `T_base_to_0()`, responsável por construir uma transformação fixa entre a base física do robô (`link_base` no ROS) e o referencial 0 da formulação DH.

Conforme a descrição implementada a partir do manual Kinova Gen2, essa transformação considera:

- Rotação de 180° em torno do eixo X.
- Translação de 0,551024 m ao longo do eixo Z.

A matriz de rotação é:

\[
R_x(180^\circ)=
\begin{bmatrix}
1&0&0\\
0&-1&0\\
0&0&-1
\end{bmatrix}
\]

A transformação homogênea é:

\[
T_{base}^{0} =
\begin{bmatrix}
1&0&0&0\\
0&-1&0&0\\
0&0&-1&0.551024\\
0&0&0&1
\end{bmatrix}
\]

Essa transformação é construída pela função:

```python
def T_base_to_0():
    M = np.eye(4)

    M[:3, :3] = np.array([
        [1,  0,  0],
        [0, -1,  0],
        [0,  0, -1]
    ])

    M[:3, 3] = [0.0, 0.0, 0.551024]

    return M
```

**Observação sobre a implementação atual:** embora a transformação esteja definida, ela ainda não é aplicada ao resultado da cinemática direta.

---

## 5. Função `forward_kinematics_full()`

A função `forward_kinematics_full(q_physical)` representa a interface destinada ao cálculo da cinemática direta completa.

Na implementação atual:

```python
def forward_kinematics_full(q_physical):
    return forward_kinematics_classic(q_physical)
```

Portanto, atualmente, ela retorna o mesmo resultado de `forward_kinematics_classic()`.

A transformação fixa `T_base_to_0()` ainda não está incorporada ao cálculo.

Para obter a pose expressa no referencial da base ROS, será necessário integrar essa transformação à composição das matrizes, respeitando a convenção de referenciais utilizada.

---

## 6. Entradas e Saídas

### Entrada

O cálculo recebe um vetor contendo os seis ângulos físicos das juntas:

```python
q_physical = [q1, q2, q3, q4, q5, q6]
```

Os valores devem estar em radianos.

### Saída

O resultado é uma matriz de transformação homogênea:

```python
T = forward_kinematics_classic(q_physical)
```

A matriz possui dimensão 4×4:

```text
[
    [R11, R12, R13, Px],
    [R21, R22, R23, Py],
    [R31, R32, R33, Pz],
    [  0,   0,   0,  1]
]
```

A posição do efetuador final pode ser extraída por:

```python
position = T[:3, 3]
```

A orientação pode ser extraída por:

```python
rotation = T[:3, :3]
```

---

## 7. Dependências

A implementação utiliza:

- Python 3.
- NumPy.

Instalação:

```bash
pip install numpy
```

---

## 8. Exemplo de Utilização

Considerando que os arquivos estejam organizados dentro de um pacote Python:

```python
import numpy as np

from .dh_classic import forward_kinematics_classic

# Ângulos físicos das seis juntas (rad)
q_physical = [
    0.0,
    0.0,
    0.0,
    0.0,
    0.0,
    0.0
]

# Cálculo da cinemática direta
T = forward_kinematics_classic(q_physical)

# Extração da posição
position = T[:3, 3]

# Extração da orientação
rotation = T[:3, :3]

print("Matriz de transformação:")
print(T)

print("\nPosição do efetuador final (m):")
print(position)

print("\nOrientação do efetuador final:")
print(rotation)
```

---

## 9. Referências

- **Kinova Robotics — Kinova Gen2 User Manual:** referência para os parâmetros geométricos, offsets das juntas e convenções de referência utilizadas na modelagem.
- **Denavit, J.; Hartenberg, R. S. (1955):** A Kinematic Notation for Lower-Pair Mechanisms Based on Matrices.
- **ROS — Robot Operating System:** referência para a representação dos referenciais e das juntas do manipulador no modelo URDF.