# shini-gateway

Leitor do autoloader **Shini SAL-810G** (Modbus-RTU por RS485) rodando no gateway **CHL3200** da Chen Hsong. Ele publica os dados de duas formas:

- **OPC-UA** em `opc.tcp://<ip-do-gateway>:4841`, na pasta `Objects/Shini`, para o Monitor de Injetoras e o UaExpert.
- **Página web** em `http://<ip-do-gateway>:8081`, que atualiza a cada segundo.

## Somente leitura

- O programa só usa a função Modbus **0x03** (leitura). Não há código de escrita.
- Os registradores **15** e **38** (liga/desliga) nunca são lidos nem escritos.
- No OPC-UA, todos os nós são somente leitura e o servidor recusa escrita, criação e remoção de nós.
- A página web só responde a `GET`.

## Ligação física

| Shini (placa 485ToDsub, borne CN1) | CHL3200 |
|---|---|
| A+ (fio marrom) | A1 |
| B− (fio azul) | B1 |

No DB9 do sLink do Shini, o **pino 3 é o A+** e o **pino 8 é o B−**.

No CHL3200, a **com2** é RS485 e corresponde ao `/dev/ttyS4`. A com1 é RS232 (`/dev/ttyS5`).

**Configuração da serial:** 9600 bps, 8N1, escravo 1. No painel do Shini, isso corresponde a F.30 = 1, F.31 = 1 e F.32 = 0. A com2 precisa estar em 9600 na página do CHL3200, em *Communication Parameters*.

## Registradores lidos

| Reg. | Conteúdo |
|---|---|
| 0, 14 | Ação atual: bit0 desligado, bit1 standby, bit2 sucção, bit3 aguardando descarga, bit4 limpeza do filtro, bit5 aguardando motor parar, bit6 alarme de filtro entupido, bit7 alarme de falta de material |
| 13 | E/S: bit0 entrada de falta de material, bit1 entrada de filtro entupido, bit4 saída de sucção, bit5 válvula de sopro, bit6 saída de alarme |
| 3–10, 16–27, 29–32, 34 | Parâmetros |
| 35–37 | Contadores |

São quatro blocos: 0–14, 16–27, 29–32 e 34–37.

## Compilar

```
pip install ziglang
./tools/build.sh          # gera build/shini_gw (ARM estático)
./tools/build.sh --x86    # gera também a versão para o PC
```

## Instalar no gateway

```
ssh root@<gw> 'cat > /usr/bin/shini_gw && chmod +x /usr/bin/shini_gw' < build/shini_gw
ssh root@<gw> 'cat > /etc/init.d/S81shini && chmod +x /etc/init.d/S81shini' < deploy/S81shini
ssh root@<gw> '/etc/init.d/S81shini start; /etc/init.d/S81shini status'
```

O log fica em `/tmp/shini_gw.log` e é zerado quando passa de 1 MB.

O script reinicia o programa se ele cair e sobe junto com o gateway, depois do programa do iChen (S80mega). As duas coisas não conflitam: o iChen lê o painel B&R pela rede, e o Shini fica na com2.

**Opções do programa:**

| Opção | Padrão | O que é |
|---|---|---|
| `-d` | `/dev/ttyS4` | porta serial |
| `-b` | `9600` | velocidade |
| `-s` | `1` | endereço do escravo |
| `-o` | `4841` | porta OPC-UA |
| `-w` | `8081` | porta web |
| `-i` | `2000` | intervalo de leitura (ms) |

## Testar sem o Shini

```
python3 test/fake_shini.py 30 &                       # mostra o /dev/pts/N criado
build/shini_gw_x86 -d /dev/pts/N -i 1000 &
pip install asyncua && python3 test/opc_test.py       # lê os nós e confirma que escrever é recusado
```

O simulador imprime no final as funções Modbus que recebeu. O esperado é `[3]`.
