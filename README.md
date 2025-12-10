# Rob-Aspirador-Inteligente
Projeto do Robô Aspirador Inteligente desenvolvido para a disciplina de Robótica.

# Robô Aspirador Inteligente — Simulação Autônoma

Este repositório apresenta a simulação de um **robô aspirador inteligente**, desenvolvida em Python, com foco em navegação autônoma, tomada de decisão e integração com ferramentas externas para monitoramento.  
O projeto reproduz, em ambiente simulado, o comportamento de um robô capaz de identificar regiões com sujeira e se deslocar de forma inteligente até elas.

## Propósito

O projeto foi criado com o objetivo de aplicar conceitos de robótica e sistemas inteligentes, explorando a integração entre software de controle, sensores simulados e ferramentas de visualização.  
Ele também serve como base para estudos acadêmicos sobre automação, IoT e sistemas reativos.

## Principais Características

- Simulação de movimento com robô diferencial  
- Detecção de sujeira por proximidade  
- Escolha automática do alvo mais relevante  
- Registro de eventos e estados da simulação  
- Comunicação via protocolo MQTT  
- Integração com fluxos e dashboard no Node-RED  
- Geração de arquivos com resultados e logs  

## Tecnologias e Ferramentas

- Python 3.10  
- Node-RED  
- MQTT  
- JSON  
- Git e GitHub  

## Organização do Repositório

Rob-Aspirador-Inteligente
├── aspirador_sim.py
├── init.py
├── node-red-flow.json
├── node-red-dashboard-flow.json
├── result_summary.json
├── sim_output.txt
├── mqtt_output.txt
├── README.md
└── .gitignore

## Execução do Projeto

1. Clone este repositório:
```bash
git clone https://github.com/LailaPereira/Rob-Aspirador-Inteligente.git

2. Entre na pasta do projeto:
cd Rob-Aspirador-Inteligente

3.Inicie a simulação:
python aspirador_sim.py

**## Monitoramento no Node-RED**

O sistema pode ser acompanhado visualmente através do Node-RED:

Inicie o Node-RED:

node-red

Importe os fluxos:

node-red-flow.json

node-red-dashboard-flow.json

Acesse o dashboard para acompanhar os dados emitidos pela simulação em tempo real.

**## Saídas da Simulação**

Durante a execução, o projeto gera arquivos que registram o comportamento do robô, incluindo decisões tomadas, detecção de sujeira e mensagens transmitidas via MQTT.

Arquivos gerados:

result_summary.json

sim_output.txt

mqtt_output.txt

**## Possíveis Extensões**

Inclusão de obstáculos dinâmicos

Implementação de mapeamento do ambiente

Algoritmos avançados de navegação

Integração com sensores físicos

Interface gráfica dedicada

