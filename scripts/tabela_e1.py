# Calcula a partir dos CSVs do E1 os valores usados no TCC e grava dados/e1_tabela.json.
# Tempo total de cada evento = atraso de detecao + atraso ate a transmissao + duracao da
# transmissao (informada no pacote seguinte) + tempo no receptor ate o fim do envio ao Telegram.
# Uso: python scripts/tabela_e1.py. Le da pasta dados/ os CSVs gravados por
# scripts/exportar_e1.py com inicio em 2026-11-07 (dia do E1 descrito no TCC).
import csv
import json
import math
import os
import statistics as st
import sys
from datetime import datetime, timedelta
from decimal import ROUND_HALF_UP, Decimal

sys.stdout.reconfigure(encoding="utf-8")
DADOS = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "dados")
T0 = "2026-11-07T14:42:00Z"  # boot do transmissor no carregador foi as 14:42:13Z (11h42 locais)
NOME = {1: "V_ALTA_PREC", 2: "V_BAIXA_PREC", 3: "V_ALTA_CRIT", 4: "V_BAIXA_CRIT", 8: "FREQ_PERT", 7: "FREQ_CRIT",
        10: "FREQ_SUSTENTADA", 5: "DELTA_V", 6: "DELTA_I", 9: "FP_BAIXO"}


def ler(m):
    arq = os.path.join(DADOS, f"e1_{m}_2026-11-07.csv")
    return [r for r in csv.DictReader(open(arq, encoding="utf-8")) if r["_time"] >= T0]


def pct(v, p):
    s = sorted(v)
    k = (len(s) - 1) * p / 100
    a, b = math.floor(k), math.ceil(k)
    return s[a] + (s[b] - s[a]) * (k - a)


def wilson(x, n, z=1.959964):
    p = x / n
    d = 1 + z * z / n
    c = (p + z * z / (2 * n)) / d
    m = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return 100 * (c - m), 100 * (c + m)


def seg(ms):
    return str(Decimal(str(ms / 1000)).quantize(Decimal("0.01"), ROUND_HALF_UP)).replace(".", ",")


def inteiro(ms):
    return f"{int(Decimal(str(ms)).quantize(Decimal('1'), ROUND_HALF_UP)):,}".replace(",", ".")


E, R, N = ler("ensaio"), ler("ensaio_resultado"), ler("notificacao")
por_seq = {int(r["seq"]): r for r in E}
tel = {int(n["seq"]): n for n in N if n["canal"] == "telegram"}

linhas, tudo_det, imediatas = [], [], []
for c, nome in NOME.items():
    rs = [r for r in R if int(r["esperado"]) == c]
    ok = sum(int(r["acerto"]) for r in rs)
    dd = [float(r["atraso_deteccao_ms"]) for r in rs]
    dq = [float(r["atraso_fila_ms"]) for r in rs]
    tot = []
    for r in rs:
        s = int(r["seq_evento"])
        if s + 1 not in por_seq:  # o pacote seguinte informa a duracao da transmissao
            continue
        tx = float(por_seq[s + 1]["t_tx_anterior_ms"])
        resto = float(r["atraso_fila_ms"]) + tx + float(tel[s]["total_ms"])
        tot.append(float(r["atraso_deteccao_ms"]) + resto)
        tudo_det.append(resto)
        if c not in (8, 10):
            imediatas.append(float(r["atraso_deteccao_ms"]) + resto)
    linhas.append({"classe": nome, "acertos": f"{ok} de {len(rs)}", "deteccao_ms": inteiro(st.median(dd)),
                   "ate_tx_ms": inteiro(st.median(dq)), "n": len(tot), "mediana_s": seg(st.median(tot)),
                   "p95_s": seg(pct(tot, 95)), "max_s": seg(max(tot))})
    print(linhas[-1])

fim = (datetime.fromisoformat(R[-1]["_time"][:19]) + timedelta(seconds=20)).strftime("%Y-%m-%dT%H:%M:%SZ")
seqs = {int(r["seq"]) for r in E if r["_time"] <= fim}
numerados = max(seqs) + 1
retornos = sum(1 for r in E if r["_time"] <= fim and r["alerta"] in ("DELTA_V", "DELTA_I") and r["esperado"] == "0")
tt = [float(n["total_ms"]) for n in N if n["canal"] == "telegram"]
resumo = {
    "acertos": sum(int(r["acerto"]) for r in R), "fases": len(R), "ic_classe": wilson(30, 30), "ic_total": wilson(300, 300),
    "numerados": numerados, "recebidos": len(seqs), "pdr": 100 * len(seqs) / numerados,
    "ic_pdr": wilson(len(seqs), numerados), "retornos_recebidos": retornos,
    "pdr_sem_retornos": 100 * (numerados - 60 - (numerados - len(seqs) - (60 - retornos))) / (numerados - 60),
    "det_mediana_ms": st.median(tudo_det), "det_p95_ms": pct(tudo_det, 95), "det_max_ms": max(tudo_det), "det_n": len(tudo_det),
    "imediatas_n": len(imediatas), "imediatas_ate_4s": sum(1 for x in imediatas if x <= 4000),
    "telegram_mediana_ms": st.median(tt), "telegram_p95_ms": pct(tt, 95), "telegram_max_ms": max(tt),
    "telegram_ate_5s": sum(1 for x in tt if x <= 5000), "telegram_acima_6s": sum(1 for x in tt if x > 6000),
    "rssi_mediana": st.median(float(r["rssi"]) for r in E), "snr_mediana": st.median(float(r["snr"]) for r in E),
}
for k, v in resumo.items():
    print(k, v)
json.dump({"linhas": linhas, "resumo": resumo}, open(os.path.join(DADOS, "e1_tabela.json"), "w", encoding="utf-8"),
          ensure_ascii=False, indent=1)
