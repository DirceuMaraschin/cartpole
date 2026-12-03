"""
========================================================================
COLETOR AUTOMÁTICO DE DADOS EXPERIMENTAIS (ESP32 -> CSV -> MATLAB)
========================================================================
Conecta na porta serial do ESP32, ativa automaticamente a telemetria CSV
em tempo real (50 Hz, sem limite de tempo) e grava direto em disco no
formato compatível com o script 'plotar_dados_bancada.m'.

Dependência única:
    pip install pyserial

Uso básico:
    python coletor_pendulo.py

Uso avançado (opcional):
    python coletor_pendulo.py --porta COM3 --arquivo ensaio_disturbio.csv
========================================================================
"""

import argparse
import os
import sys
import threading
import time
from datetime import datetime

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    print("\n[ERRO] A biblioteca 'pyserial' não está instalada.")
    print("Instale executando no terminal:\n    pip install pyserial\n")
    sys.exit(1)

CABECALHO_CSV = "t_s,modo,theta_deg,theta_dot,x_m,x_dot,S,a_ms2"
COMANDOS_ESP32 = {"i", "e", "s", "a", "b", "c", "z", "p", "g", "r", "t"}


def selecionar_porta(porta_cli: str | None) -> str:
    """Detecta automaticamente a porta serial do ESP32 ou permite escolher."""
    if porta_cli:
        return porta_cli

    portas = list(serial.tools.list_ports.comports())
    if not portas:
        print("\n[ERRO] Nenhuma porta serial encontrada.")
        print("Verifique o cabo USB do ESP32 e feche o Monitor Serial da Arduino IDE.")
        sys.exit(1)

    if len(portas) == 1:
        p = portas[0]
        print(f"[INFO] Porta detectada automaticamente: {p.device} ({p.description})")
        return p.device

    print("\nPortas seriais disponíveis:")
    for idx, p in enumerate(portas, start=1):
        destaque = ""
        desc_low = (p.description or "").lower()
        if any(k in desc_low for k in ("cp210", "ch340", "ftdi", "usb", "uart", "jtag", "silicon")):
            destaque = "  <-- provável ESP32"
        print(f"  [{idx}] {p.device} - {p.description}{destaque}")

    while True:
        try:
            escolha = input("\nDigite o número da porta do ESP32: ").strip()
            i = int(escolha)
            if 1 <= i <= len(portas):
                return portas[i - 1].device
        except (ValueError, EOFError):
            pass
        print("Opção inválida. Tente novamente.")


def parse_linha_csv(linha: str) -> list[float] | None:
    """Valida se a linha recebida contém exatamente as 8 colunas numéricas do ESP32."""
    partes = linha.split(",")
    if len(partes) != 8:
        return None
    try:
        vals = [float(x) for x in partes]
    except ValueError:
        return None
    # Coluna 2 é o modo (3 = SWINGUP, 4 = EQUILIBRIO/SMC)
    if int(round(vals[1])) not in (3, 4):
        return None
    return vals


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Coletor contínuo de dados do pêndulo invertido (ESP32 -> CSV)."
    )
    parser.add_argument(
        "--porta", "-p", type=str, default="COM5",
        help="Porta serial (padrão: COM5)."
    )
    parser.add_argument(
        "--baud", "-b", type=int, default=115200,
        help="Taxa de transmissão (padrão: 115200)."
    )
    parser.add_argument(
        "--arquivo", "-o", type=str, default="dados_pendulo.csv",
        help="Nome do arquivo CSV de saída (padrão: dados_pendulo.csv)."
    )
    parser.add_argument(
        "--backup", action="store_true",
        help="Se ativado, adiciona data/hora ao nome do arquivo para não sobrescrever."
    )
    args = parser.parse_args()

    arquivo_saida = args.arquivo
    if args.backup:
        base, ext = os.path.splitext(arquivo_saida)
        carimbo = datetime.now().strftime("%Y%m%d_%H%M%S")
        arquivo_saida = f"{base}_{carimbo}{ext or '.csv'}"

    porta = selecionar_porta(args.porta)

    print("\n==============================================================")
    print("        COLETOR CONTÍNUO DO PÊNDULO INVERTIDO (ESP32)         ")
    print("==============================================================")
    print(f"Porta serial   : {porta} @ {args.baud} bps")
    print(f"Arquivo CSV    : {os.path.abspath(arquivo_saida)}")
    print("--------------------------------------------------------------")
    print("Comandos disponíveis durante a coleta (digite e dê Enter):")
    print("  i / e   -> iniciar Swing-Up+SMC / modo elevação manual")
    print("  s       -> parar o pêndulo")
    print("  m       -> marcar instante de um distúrbio aplicado na haste")
    print("  g / p   -> mostrar ganhos SMC / posição atual")
    print("  q       -> encerrar coleta e salvar arquivo (ou Ctrl+C)")
    print("==============================================================\n")

    try:
        ser = serial.Serial(porta, args.baud, timeout=0.1)
    except serial.SerialException as exc:
        print(f"\n[ERRO] Não foi possível abrir {porta}: {exc}")
        print("Dica: feche o Monitor Serial da Arduino IDE antes de rodar este script.")
        sys.exit(1)

    parar_evento = threading.Event()
    lock_serial = threading.Lock()

    estado = {
        "amostras": 0,
        "ultimo_t": 0.0,
        "ultimo_modo": 0,
        "ultimo_theta": 0.0,
        "ultimo_x_mm": 0.0,
        "ultimo_S": 0.0,
        "ultimo_a": 0.0,
        "csv_ativo": False,
        "enviou_t_auto": False,
        "marcas": [],
    }

    def enviar_esp32(cmd: str) -> None:
        with lock_serial:
            ser.write(f"{cmd}\n".encode("ascii"))
            ser.flush()

    def thread_teclado() -> None:
        while not parar_evento.is_set():
            try:
                entrada = input().strip().lower()
            except EOFError:
                parar_evento.set()
                break

            if not entrada:
                continue

            if entrada == "q":
                parar_evento.set()
                break
            elif entrada == "m":
                t_atual = estado["ultimo_t"]
                estado["marcas"].append(t_atual)
                print(f"\n>>> [MARCA #{len(estado['marcas'])}] Distúrbio registrado em t = {t_atual:.2f} s <<<\n")
            elif entrada in COMANDOS_ESP32:
                enviar_esp32(entrada)
                print(f"[CMD -> ESP32] Enviado '{entrada}'")
            else:
                print(f"[AVISO] Comando '{entrada}' desconhecido. Use: i, e, s, m, g, p, q.")

    t_input = threading.Thread(target=thread_teclado, daemon=True)
    t_input.start()

    ultimo_status_wall = time.monotonic()

    try:
        with open(arquivo_saida, "w", encoding="utf-8", newline="") as f:
            f.write(CABECALHO_CSV + "\n")
            f.flush()

            print("[INFO] Aguardando dados do ESP32 (o homing automático inicia agora)...\n")

            while not parar_evento.is_set():
                try:
                    raw = ser.readline()
                except serial.SerialException as exc:
                    print(f"\n[ERRO] Conexão serial perdida: {exc}")
                    break

                if not raw:
                    continue

                linha = raw.decode("utf-8", errors="ignore").strip()
                if not linha:
                    continue

                vals = parse_linha_csv(linha)
                if vals is not None:
                    estado["csv_ativo"] = True
                    f.write(linha + "\n")
                    estado["amostras"] += 1
                    estado["ultimo_t"] = vals[0]
                    estado["ultimo_modo"] = int(round(vals[1]))
                    estado["ultimo_theta"] = vals[2]
                    estado["ultimo_x_mm"] = vals[4] * 1000.0
                    estado["ultimo_S"] = vals[6]
                    estado["ultimo_a"] = vals[7]

                    # Grava no disco periodicamente para não perder dados em quedas
                    if (estado["amostras"] % 10) == 0:
                        f.flush()

                    # Exibe resumo limpo a cada 1 segundo em vez de poluir a tela a 50 Hz
                    agora = time.monotonic()
                    if agora - ultimo_status_wall >= 1.0:
                        ultimo_status_wall = agora
                        nome_modo = "SMC  " if estado["ultimo_modo"] == 4 else "SWING"
                        print(
                            f"[GRAVANDO {nome_modo}] t={estado['ultimo_t']:6.2f}s | "
                            f"amostras={estado['amostras']:5d} | "
                            f"theta={estado['ultimo_theta']:+6.2f} deg | "
                            f"x={estado['ultimo_x_mm']:+6.1f} mm | "
                            f"S={estado['ultimo_S']:+6.3f} | "
                            f"a={estado['ultimo_a']:+5.2f} m/s^2"
                        )
                else:
                    # Mensagem normal de texto vinda do ESP32
                    print(f"[ESP32] {linha}")

                    if "Telemetria CSV em tempo real" in linha or linha == CABECALHO_CSV:
                        estado["csv_ativo"] = True
                    elif "Telemetria texto resumida" in linha:
                        estado["csv_ativo"] = False

                    # Assim que o setup termina (ou se já estiver rodando em modo texto),
                    # envia 't' automaticamente para ligar o streaming CSV a 50 Hz.
                    if not estado["csv_ativo"] and not estado["enviou_t_auto"]:
                        if (
                            "3/4 - Indo ao centro" in linha
                            or linha.startswith("SWING ang=")
                            or linha.startswith("SMC ang=")
                        ):
                            estado["enviou_t_auto"] = True
                            time.sleep(0.15)
                            enviar_esp32("t")
                            print("[AUTO] Comando 't' enviado para ativar CSV em tempo real (50 Hz).")

            f.flush()

    except KeyboardInterrupt:
        print("\n[INFO] Coleta interrompida pelo usuário (Ctrl+C).")
    finally:
        parar_evento.set()
        if ser.is_open:
            ser.close()

    print("\n==============================================================")
    print("                     RESUMO DA COLETA                         ")
    print("==============================================================")
    print(f"Arquivo salvo    : {os.path.abspath(arquivo_saida)}")
    print(f"Total de amostras: {estado['amostras']}")
    if estado["amostras"] > 0:
        print(f"Tempo registrado : {estado['ultimo_t']:.2f} s")
    if estado["marcas"]:
        marcas_txt = ", ".join(f"{t:.2f} s" for t in estado["marcas"])
        print(f"Distúrbios (m)   : {marcas_txt}")
    print("Agora basta executar 'plotar_dados_bancada.m' no MATLAB!")
    print("==============================================================\n")


if __name__ == "__main__":
    main()