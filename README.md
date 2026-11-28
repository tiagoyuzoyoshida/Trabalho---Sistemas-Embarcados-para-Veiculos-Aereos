## Melhorias implementadas

As alterações foram concentradas em `YMFC-AL_Flight_controller.ino`, focando em estabilidade do controle PID e segurança contra falhas de comunicação (sensor IMU e receptor de rádio). Os demais arquivos base (`YMFC-AL_setup.ino` e `YMFC-AL_esc_calibrate.ino`) e o layout da EEPROM foram mantidos sem alterações.

### Sensor suportado

Este projeto foi desenvolvido e testado apenas com o giroscópio/acelerômetro MPU-6050. Embora `YMFC-AL_setup.ino` também detecte e permita configurar um L3G4200D ou L3GD20H, `YMFC-AL_Flight_controller.ino` e `YMFC-AL_esc_calibrate.ino` só implementam a leitura de dados para o MPU-6050 (`eeprom_data[31] == 1`). Se o `setup.ino` for executado com um desses outros sensores, o `Flight_controller.ino` detecta a incompatibilidade na inicialização e trava com o LED de aviso (D12) aceso, em vez de voar sem dados de IMU.

### 1. Derivada do PID sobre a medição (*Derivative on Measurement*)

No controlador original, o termo derivativo de cada eixo era calculado sobre o erro (`gyro - setpoint`). Como o *setpoint* entra diretamente na diferença entre iterações, qualquer movimento brusco nos sticks do rádio gerava um pico no termo D (*derivative kick*), causando trancos nos motores.

Para resolver isso, o cálculo de cada eixo foi unificado na função `pid_axis_step()` (chamada para *roll*, *pitch* e *yaw* dentro de `calculate_pid()`), passando a derivar apenas a variação da leitura do giroscópio (`gyro_input - *last_gyro_input`). Além disso, no momento em que os motores são armados (`start == 2`), o estado anterior do termo derivativo (`pid_last_*_d_input`) passa a ser inicializado com a leitura atual do giroscópio em vez de zero, evitando um pulso espúrio logo na partida. Com *setpoint* constante, a resposta do controlador permanece matematicamente idêntica à original.

> Responsável: Tiago Yuzo Yoshida Simao - 15642202

### 2. Anti-windup do integrador

Originalmente, o integrador somava `i_gain * erro` em todos os ciclos, sendo limitado apenas à faixa de `±pid_max` (±400). Em manobras mais fortes ou perturbações prolongadas, a saída total do PID já podia estar saturada em ±400 enquanto o termo integral continuava crescendo. Quando o erro invertia de sinal, o integrador demorava para descarregar, gerando *overshoot* na resposta.

Na função `pid_axis_step()`, foi adicionada uma lógica de congelamento condicional (*clamping*): antes de atualizar `*i_mem`, verifica-se se a saída já está saturada na mesma direção em que o erro a empurra (`(output > max_output && error > 0) || (output < -max_output && error < 0)`). Se estiver, o integrador é mantido congelado até que o erro inverta ou a saída deixe a saturação, permitindo recuperação imediata. Fora da região de saturação, o comportamento é idêntico ao código original.

> Responsável: Eduardo Henrique Wenceslau Santana - 15448734 

### 3. Timeout nas leituras I²C do MPU-6050

O código original utilizava laços bloqueantes sem limite (`while(Wire.available() < 14);` em `gyro_signalen()` e `while(Wire.available() < 1);` em `set_gyro_registers()`). O ponto mais crítico é que, dentro do `loop()`, a leitura do giroscópio acontece justamente no intervalo em que os pinos dos ESCs (`PORTD`, D4–D7) já foram colocados em nível alto e ainda aguardam o momento de voltar para nível baixo. Se o MPU-6050 deixasse de responder, o microcontrolador travaria com as quatro saídas travadas em nível alto.

Para evitar esse travamento, foram criadas as funções `timeout_elapsed()` (usando subtração sem sinal em `uint32_t`, de modo a suportar o *overflow* de `micros()` a cada ~71 minutos) e `wait_for_gyro_bytes()`, com limite definido por `I2C_TIMEOUT_US` em 1000 µs — uma leitura normal de 14 bytes a 400 kHz (`TWBR = 12`) leva em torno de 350 µs, deixando margem de folga.

Com isso, `gyro_signalen()` passa a retornar `boolean`:
- **Durante o voo (`loop()`)**: em caso de falha, a flag `gyro_fault` é ativada, desarmando o quadricóptero (`start = 0`, voltando os ESCs para pulsos de 1000 µs), acendendo o LED de aviso (D12) e bloqueando novas tentativas de armar até que o sistema seja reiniciado.
- **Na inicialização (`setup()` e `set_gyro_registers()`)**: o programa acende o LED e entra em `while(1)delay(10);`, seguindo o mesmo padrão de parada segura já adotado no código base.

> Responsável: Guilherme Maximiano Santos Lazzarini - 17818639 

### 4. Failsafe por perda de sinal do rádio

No firmware original não havia detecção de perda de sinal do receptor: caso o rádio perdesse comunicação, os canais mantinham indefinidamente o último valor lido.

Para tratar esse cenário, a interrupção do receptor (`ISR(PCINT0_vect)`) passou a registrar o instante da última borda de descida do canal de aceleração (`receiver_last_throttle_edge_us`, pino D10). A cada iteração do `loop()`, esse valor é lido de forma atômica (`noInterrupts()` / `interrupts()`) e comparado com o limite `RECEIVER_TIMEOUT_US` (100 ms).

- Se o sinal estiver ausente ou vencido, o drone não pode ser armado.
- Se a perda ocorrer com o drone já armado (`start == 2`), `failsafe_step()` aciona `failsafe_active`: os comandos de *roll*, *pitch* e *yaw* são centralizados em 1500 µs (mantendo a aeronave nivelada no modo *auto-level*) e a aceleração parte do menor valor entre o stick atual e 1500 µs (`FAILSAFE_MAX_START_THROTTLE_US`), reduzindo 1 µs a cada 10 ciclos de 4 ms (`FAILSAFE_LOOPS_PER_STEP`, cerca de 16 s de 1500 até 1100 µs).
- Ao atingir `ESC_IDLE_US` (1100 µs), os motores são desarmados (`start = 0`). O estado de failsafe permanece travado até o desarme (`failsafe_reset()`), evitando retomadas abruptas no ar.

> Responsável: Vinicius de Oliveira Ribeiro - 15498122