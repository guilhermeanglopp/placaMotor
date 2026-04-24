# MotorController (ESP32 + Modbus RTU + LinkerWX)

Projeto em **PlatformIO** para **ESP32** que integra:

- **Modbus RTU (RS-485 / MAX485)** para comandar e ler telemetria de um inversor/drive.
- **LinkerWX** via **TCP/WiFi** para receber comandos remotamente e enviar telemetria.
- **Leitura de RPM por interrupção** (sensor externo).
- **Display TM1637** (4 ou 6 dígitos) para exibir RPM.

O foco do código é manter o sistema **responsivo a comandos** e evitar conflitos no RS‑485 controlando explicitamente o pino **DE/RE** do transceiver (MAX485).

---

## Visão geral do funcionamento

- **Entrada de comandos**
  - **Serial (USB)**: você digita comandos no Serial Monitor.
  - **Remoto (LinkerWX)**: o servidor envia pacotes `RECV`, e o callback converte em comando.

- **Execução dos comandos**
  - Comandos como `START/STOP/REVERSE/EMERGENCY` e ajustes de frequência são convertidos em uma requisição Modbus (write).
  - A execução Modbus passa por uma **máquina de estados** que garante **uma transação por vez** e controla `DE` de forma centralizada.

- **Telemetria**
  - Periodicamente o ESP32 lê registradores Modbus em etapas (step 0..17) e preenche a struct `TelemetryData`.
  - Quando um ciclo completo é obtido, a telemetria fica “fresh” e pode ser enviada via LinkerWX para um destino 1:1.

- **RPM**
  - Um ISR (`detectPulseRPM`) mede o intervalo entre pulsos.
  - A cada ~1s é calculado `rpmAtual` e mostrado no TM1637 e também publicado na telemetria.

---

## Arquitetura do código (alto nível)

O código principal está em `src/main.cpp` e é organizado em blocos:

- **LinkerWX / TCP**
  - Conexão com servidor TCP
  - Registro (`MYID`), keep-alive, callbacks (`onSRV`, `onRECV`, `onERR`)

- **Parser de comandos**
  - `serialCommandInterpreter()` acumula linha e chama `processSerialCommand()`
  - `onRECV()` recebe comandos remotos e também chama `processSerialCommand()`
  - `processSerialCommand()` entende os comandos e agenda ações

- **Modbus RTU**
  - Configuração da UART `Serial1` (pinos RX/TX)
  - Controle do pino `MODBUS_DERE_PIN` (DE/RE do MAX485)
  - Leitura em etapas dos registradores de telemetria

- **FSM (máquina de estados) do Modbus**
  - Centraliza quando é permitido transmitir/receber no barramento.
  - Prioriza **comandos** sobre **telemetria**.
  - Aplica `ERROR_BACKOFF` se ocorrerem erros repetidos.

---

## Máquina de estados do Modbus (por que existe)

Em RS‑485 half‑duplex, é comum travar quando duas partes “brigam” pelo barramento ou quando o pino `DE` fica em estado errado.

Por isso o código usa wrappers:

- `modbusReadRegistersSafe(...)`
- `modbusWriteRegisterSafe(...)`

Eles chamam **internamente**:

- `preTxModbus()` → coloca `DE=HIGH`
- operação Modbus (read/write)
- `postTxModbus()` → flush + coloca `DE=LOW`

E a função `runModbusStateMachine()` define *quando* é permitido executar uma operação:

- **Prioridade 1**: executar comando pendente (`modbusCmdReq.pending`)
- **Prioridade 2**: executar 1 step de telemetria (`telemetryStepPending`)
- **Backoff**: se falhar N vezes seguidas, pausa (`MODBUS_BACKOFF_MS`) para não “martelar” o barramento

---

## Comandos disponíveis (Serial e Linker)

No terminal serial, envie (um por linha):

- **`HELP`**: lista comandos
- **`START`**: inicia motor (forward)
- **`STOP`**: para motor
- **`REVERSE`**: inicia em reverso
- **`EMERGENCY`**: parada de emergência
- **`STATUS`**: imprime algumas leituras Modbus no serial
- **`SET2000=VAL`**: escreve `VAL` no registrador `0x2000`
- **`30`** ou **`45.5`**: interpreta como frequência (Hz) e escreve em `0x1000` (valor \(\times 100\))

Pelo LinkerWX, comandos podem chegar como:

- `cmd=START`
- `cmd=45.5`

O prefixo `cmd=` é removido automaticamente.

---

## Envio de telemetria via LinkerWX

Quando `telemetryReady()` retorna true, o código monta um payload do tipo:

- `fa=...;fs=...;v=...;rpm=...;tq=...;...`

E envia via `SEND` para um destino 1:1:

- `TARGET_DISPLAY_GROUP`
- `TARGET_DISPLAY_ID`

O envio atual é feito em intervalos (ex.: a cada 10s).

---

## Configuração rápida

Edite em `src/main.cpp`:

- **WiFi**: `ssid`, `password`
- **Servidor TCP**: `serverIP`, `serverPort`
- **LinkerWX**: `DEVICE_ID`, `GRUPO`, `TOKEN`
- **Destino telemetria**: `TARGET_DISPLAY_GROUP`, `TARGET_DISPLAY_ID`
- **Modbus**:
  - `MODBUS_SLAVE_ID`
  - `MODBUS_RX_PIN`, `MODBUS_TX_PIN`
  - `MODBUS_DERE_PIN` (DE/RE do MAX485)

---

## Build e upload (PlatformIO)

1. Abra o projeto no VSCode + PlatformIO.
2. Selecione o ambiente do ESP32.
3. Compile e faça upload normalmente pelo PlatformIO.
4. Abra o Serial Monitor em **115200**.

---

## Observações importantes de hardware (RS‑485)

- RS‑485 é **half‑duplex**: `DE` precisa estar **LOW** para receber e só ficar **HIGH** durante transmissão.
- Se o MAX485 esquenta muito, é forte indício de:
  - curto em A/B,
  - A/B invertidos,
  - dois drivers transmitindo ao mesmo tempo,
  - ou falta/erro de terminação/bias.

---

## Licença

Defina a licença do projeto (ex.: MIT) conforme sua preferência.

