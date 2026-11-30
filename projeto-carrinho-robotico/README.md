<div align="center">

# 🚗 Carrinho Robótico IoT

**Carrinho controlado por dashboard Node-RED via MQTT, com detecção de obstáculos, seguidor de linha e registro de dados em banco SQLite.**

![ESP32](https://img.shields.io/badge/ESP32-Arduino-00979D?logo=arduino&logoColor=white)
![MQTT](https://img.shields.io/badge/MQTT-Mosquitto-660066?logo=eclipsemosquitto&logoColor=white)
![Node-RED](https://img.shields.io/badge/Node--RED-Dashboard-8F0000?logo=nodered&logoColor=white)
![SQLite](https://img.shields.io/badge/SQLite-Database-003B57?logo=sqlite&logoColor=white)

</div>

---

## 📑 Sumário

- [Sobre o projeto](#-sobre-o-projeto)
- [Funcionalidades](#-funcionalidades)
- [Arquitetura](#-arquitetura)
- [Hardware](#-hardware)
- [Esquema de ligação (pinagem)](#-esquema-de-ligação-pinagem)
- [Estrutura do repositório](#-estrutura-do-repositório)
- [Como executar](#-como-executar)
- [Tópicos MQTT](#-tópicos-mqtt)
- [Banco de dados](#-banco-de-dados)
- [Dashboard Node-RED](#-dashboard-node-red)
- [Solução de problemas](#-solução-de-problemas)
- [Equipe](#-equipe)
- [Licença](#-licença)

---

## 📖 Sobre o projeto

Este projeto é um **carrinho robótico conectado**, desenvolvido como trabalho prático acadêmico. Um **ESP32** controla os motores e lê os sensores; toda a comunicação com o usuário acontece por **MQTT** (broker **Mosquitto**) e por um **dashboard em Node-RED**, que também grava as leituras dos sensores em um banco **SQLite**.

## ✨ Funcionalidades

- 🎮 **Controle manual** pelo dashboard (frente, trás, esquerda, direita, parar).
- 🛑 **Detecção de obstáculos** com sensor ultrassônico HC-SR04 montado em um servo (varredura).
- ➖ **Seguidor de linha preta** com 2 sensores infravermelhos (IR).
- 🗄️ **Registro de dados** (distância, ângulo do servo, sensores IR) em SQLite.
- ⚙️ **Configuração remota** (limite de distância, varredura) via MQTT.
- 📡 **Confirmações (ack)** dos comandos enviados de volta ao dashboard.

## 🏗️ Arquitetura

```mermaid
flowchart LR
    U[👤 Usuário] -->|navegador| D[Dashboard Node-RED]
    D <-->|MQTT| B[(Broker Mosquitto)]
    B <-->|Wi-Fi / MQTT| E[ESP32]
    E --> M[Motores via L298N]
    E --> S[HC-SR04 + Servo MG90S]
    E --> I[2x Sensores IR]
    D -->|INSERT| DB[(SQLite)]
```

Fluxo resumido:

1. O usuário clica em um botão no dashboard.
2. O Node-RED publica o comando em um tópico MQTT.
3. O ESP32 (inscrito no tópico) executa o comando e responde com um *ack*.
4. O ESP32 publica as leituras dos sensores; o Node-RED as exibe e grava no banco.

## 🔧 Hardware

| Componente | Função |
|---|---|
| ESP32 | Microcontrolador com Wi-Fi |
| Ponte H L298N | Driver dos motores DC |
| Sensor ultrassônico HC-SR04 | Medição de distância / obstáculos |
| Servo MG90S | Gira o sensor ultrassônico (varredura) |
| 2× sensor IR | Seguidor de linha |
| Step-down LM2596 | Regulação de tensão |
| Protoboard e jumpers | Montagem do circuito |
| Chassi 4 rodas + motores DC | Estrutura do carrinho |
| Pilhas/baterias | Alimentação |

## 🔌 Esquema de ligação (pinagem)

| Componente | Pino do componente | Pino do ESP32 |
|---|---|---|
| L298N | IN1 | GPIO `26` |
| L298N | IN2 | GPIO `27` |
| L298N | IN3 | GPIO `33` |
| L298N | IN4 | GPIO `13` |
| L298N | ENA / ENB | GPIO `25` / `32` |
| HC-SR04 | TRIG | GPIO `18` |
| HC-SR04 | ECHO | GPIO `19` |
| Servo MG90S | Sinal | GPIO `16` |
| IR esquerdo | OUT | GPIO `34` |
| IR direito | OUT | GPIO `35` |


## 📂 Estrutura do repositório

```text
carrinho-robotico/
├── firmware/
│   └── carrinho_esp32/
│       ├── carrinho_esp32.ino      # código do ESP32
│       └── secrets.h.example       # modelo de credenciais (Wi-Fi / MQTT)
├── node-red/
│   └── flows.json                  # fluxos exportados do Node-RED
├── mosquitto/
│   └── mosquitto.conf              # configuração do broker
├── database/
│   └── schema.sql                  # criação da tabela SQLite
├── docs/                           # fotos, diagramas, documentação técnica
├── .gitignore
├── LICENSE
└── README.md
```

## 🚀 Como executar

### Pré-requisitos

- [Arduino IDE](https://www.arduino.cc/en/software) com suporte à placa **ESP32** instalado
- Biblioteca **PubSubClient** (MQTT) e a biblioteca do servo para ESP32 (ex.: `ESP32Servo`)
- [Node.js](https://nodejs.org/) e [Node-RED](https://nodered.org/)
- Nós do Node-RED: `node-red-dashboard` e `node-red-node-sqlite`
- [Mosquitto](https://mosquitto.org/download/)

### 1. Clonar o repositório

```bash
git clone https://github.com/SEU-USUARIO/carrinho-robotico.git
cd carrinho-robotico
```

### 2. Iniciar o broker Mosquitto

```bash
mosquitto -c mosquitto/mosquitto.conf -v
```

> O notebook que roda o Mosquitto e o ESP32 precisam estar **na mesma rede Wi-Fi**. Descubra o IP do notebook (`ipconfig` no Windows ou `ip a` no Linux) e libere a porta **1883** no firewall.

### 3. Importar os fluxos no Node-RED

1. Inicie o Node-RED (`node-red`) e abra `http://localhost:1880`.
2. Menu ☰ → **Import** → selecione `node-red/flows.json`.
3. Confira o nó de configuração do broker MQTT (endereço `localhost` ou o IP do notebook).
4. Crie o banco rodando `database/schema.sql` e aponte o nó SQLite para o arquivo `.db`.
5. Clique em **Deploy**.

### 4. Gravar o firmware no ESP32

1. Copie `firmware/carrinho_esp32/secrets.h.example` para `secrets.h` e preencha:

   ```cpp
   #define WIFI_SSID     "nome-da-rede"
   #define WIFI_PASSWORD "senha-da-rede"
   #define MQTT_SERVER   "192.168.0.X"   // IP do notebook com o Mosquitto
   #define MQTT_PORT     1883
   ```

2. Abra `carrinho_esp32.ino` na Arduino IDE.
3. Selecione a placa **ESP32 Dev Module** e a porta COM correta.
4. Faça o upload e abra o **Monitor Serial** (115200 baud). Você deve ver a mensagem **"MQTT conectado"**.

### 5. Usar o dashboard

Abra `http://localhost:1880/ui` e controle o carrinho.

## 📡 Tópicos MQTT

| Tópico | Direção | Descrição |
|---|---|---|
| `carrinho/comando` | Node-RED → ESP32 | Comandos de movimento (`frente`, `tras`, `esquerda`, `direita`, `parar`, `seguir linha`) |
| `carrinho/config` | Node-RED → ESP32 | Configurações (limite de distância, varredura) |
| `carrinho/ack` | ESP32 → Node-RED | Confirmação/estado do comando |
| `carrinho/sensores` | ESP32 → Node-RED | Leituras de distância, ângulo do servo e IR |

## 🗄️ Banco de dados

Tabela `leitura_distancia` (SQLite):

```sql
CREATE TABLE IF NOT EXISTS leitura_distancia (
    id            INTEGER PRIMARY KEY AUTOINCREMENT,
    ts            TEXT    NOT NULL,
    distancia_cm  REAL,
    angulo_servo  INTEGER,
    ir_esq        INTEGER,
    ir_dir        INTEGER
);
```

| Coluna | Descrição |
|---|---|
| `ts` | Data/hora da leitura |
| `distancia_cm` | Distância medida pelo HC-SR04 |
| `angulo_servo` | Ângulo do servo no momento da leitura |
| `ir_esq` / `ir_dir` | Estado dos sensores infravermelhos |

## 🖥️ Dashboard Node-RED

<img src="imagens\Node-red.png"/>

```markdown
![Dashboard](docs/dashboard.png)
![Carrinho montado](docs/carrinho.jpg)
```

## 👥 Equipe

- **Isabela Braga**
- **João Pedro**
