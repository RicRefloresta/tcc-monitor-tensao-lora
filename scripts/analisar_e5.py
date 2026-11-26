"""Analise do ensaio de campo E5 (refrigerador, 26/10 a 01/11/2026) a partir dos CSVs da pasta dados/.
Uso: python scripts/analisar_e5.py (depois de exportar o periodo com scripts/exportar_influx.py)."""
import csv
import os
import statistics as st
from collections import Counter, defaultdict
from datetime import datetime, timedelta

DADOS = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "dados")
loc = lambda t: datetime.fromisoformat(t.replace("Z", "+00:00")).replace(tzinfo=None) - timedelta(hours=3)
ler = lambda nome: list(csv.DictReader(open(os.path.join(DADOS, nome), encoding="utf-8")))
J = sorted(ler("janela_5min_2026-10-26_2026-11-02.csv"), key=lambda r: r["_time"])
E = sorted(ler("energia_2026-10-26_2026-11-02.csv"), key=lambda r: r["_time"])
S = sorted(ler("sistema_2026-10-26_2026-11-02.csv"), key=lambda r: r["_time"])
A, B = datetime(2026, 10, 26), datetime(2026, 11, 2)
CODIGOS = {1: "V_ALTA_PREC", 2: "V_BAIXA_PREC", 3: "V_ALTA_CRIT", 4: "V_BAIXA_CRIT", 5: "DELTA_V",
           6: "DELTA_I", 7: "FREQ_CRIT", 8: "FREQ_PERT", 9: "FP_BAIXO", 10: "FREQ_SUSTENTADA"}
dia = lambda t: t.strftime("%d/%m")
q = lambda xs, p: sorted(xs)[min(len(xs) - 1, int(p * len(xs)))]

print("=== Janelas (lote diario)")
porDia = Counter(dia(loc(r["_time"])) for r in J)
print("por dia:", dict(porDia), "| total", len(J), "de", 7 * 288)
amostras = [int(r["amostras"]) for r in J]
print("amostras: mediana %d, min %d, max %d" % (st.median(amostras), min(amostras), max(amostras)))
for r in J:
    if int(r["amostras"]) < 1150:
        print("  janela com menos amostras:", loc(r["_time"]).strftime("%d/%m %H:%M"), r["amostras"])
mascaras = Counter()
for r in J:
    m = int(float(r["mascara_alertas"] or 0))
    for c, nome in CODIGOS.items():
        if m & (1 << c):
            mascaras[nome] += 1
print("janelas com cada alerta na mascara:", dict(mascaras))

print("\n=== Leituras de 10 min (Equacao 9)")
n = amostras
vr = [float(r["v_rms"]) for r in J]
v10 = [((n[k] * vr[k] ** 2 + n[k + 1] * vr[k + 1] ** 2) / (n[k] + n[k + 1])) ** 0.5 for k in range(0, len(J) - 1, 2)]
faixa = lambda v: "adequada" if 202 <= v <= 231 else ("precaria" if 191 <= v < 202 or 231 < v <= 233 else "critica")
cont = Counter(faixa(v) for v in v10)
print("intervalos", len(v10), dict(cont))
print("DRP %.2f%% | DRC %.2f%%" % (100 * cont["precaria"] / len(v10), 100 * cont["critica"] / len(v10)))
print("V10 min %.1f max %.1f mediana %.1f" % (min(v10), max(v10), st.median(v10)))
limites = (191, 202, 231, 233)
print("a menos de 1,1 V de um limite:", sum(1 for v in v10 if any(abs(v - l) < 1.1 for l in limites)))
print("v_min das janelas: %.1f | v_max das janelas: %.1f" % (min(float(r["v_min"]) for r in J), max(float(r["v_max"]) for r in J)))
fm = Counter(r["f_media"] for r in J)
print("f_media das janelas:", dict(fm))

print("\n=== Reinicios")
for r in S:
    if r.get("evento") == "boot":
        print("  boot", r.get("no"), loc(r["_time"]).strftime("%d/%m %H:%M:%S"), "reset", r.get("reset"), "fw", r.get("fw"))

print("\n=== Lotes")
for r in S:
    if r.get("evento") == "lote":
        print("  lote", loc(r["_time"]).strftime("%d/%m %H:%M"),
              {k: r[k] for k in r if k not in ("_time", "result", "table", "evento", "no") and r[k] != ""})

print("\n=== Pacotes de tempo real")
pts = [r for r in E if r.get("seq") and A <= loc(r["_time"]) < B]
pd = Counter(dia(loc(r["_time"])) for r in pts)
print("por dia:", dict(pd), "| total", len(pts))
seqs = [int(float(r["seq"])) for r in pts]
uni = sorted(set(seqs))
print("seq de %d a %d | esperados %d | unicos recebidos %d | repetidos %d"
      % (uni[0], uni[-1], uni[-1] - uni[0] + 1, len(uni), len(seqs) - len(uni)))
quedas = [(a, b) for a, b in zip(uni, uni[1:]) if b < a]
print("seq reiniciou (reinicio do TX):", quedas[:5])
lacunas = sorted(((b - a - 1, a, b) for a, b in zip(uni, uni[1:]) if b - a > 1), reverse=True)
print("maiores lacunas de seq:", lacunas[:5], "| total de lacunas", len(lacunas))
porSeq = {int(float(r["seq"])): loc(r["_time"]) for r in pts}
grande = lacunas[0]
print("lacuna maior entre", porSeq[grande[1]].strftime("%d/%m %H:%M:%S"), "e", porSeq[grande[2]].strftime("%d/%m %H:%M:%S"))
semQueda = uni[-1] - uni[0] + 1 - grande[0]
print("PDR geral %.2f%% | PDR fora da queda de energia do receptor %.2f%% (%d de %d)"
      % (100 * len(uni) / (uni[-1] - uni[0] + 1), 100 * len(uni) / semQueda, len(uni), semQueda))
ev = Counter(r["alerta"] for r in pts if r.get("evento") in ("1", "1.0", "true"))
hb = sum(1 for r in pts if r.get("evento") in ("0", "0.0", "false"))
print("pacotes de evento por alerta:", dict(ev), "| verificacoes de vida", hb)
di = Counter(dia(loc(r["_time"])) for r in pts if r["alerta"] == "DELTA_I" and r.get("evento") in ("1", "1.0", "true"))
print("eventos DELTA_I por dia:", dict(di))
rssi = [float(r["rssi"]) for r in pts if r.get("rssi")]
snr = [float(r["snr"]) for r in pts if r.get("snr")]
print("RSSI mediana %.0f (%.0f a %.0f) | SNR mediana %.1f (%.1f a %.1f)" % (st.median(rssi), min(rssi), max(rssi), st.median(snr), min(snr), max(snr)))

print("\n=== Aquisicao e classificacao (P2, RF01)")
ta = [float(r["t_aquisicao_ms"]) for r in pts if r.get("t_aquisicao_ms") and float(r["t_aquisicao_ms"]) > 0]
tz = sum(1 for r in pts if r.get("t_aquisicao_ms") and float(r["t_aquisicao_ms"]) == 0)
print("t_aquisicao_ms > 0: %d pacotes, mediana %.0f, p95 %.0f, max %.0f | nulos %d" % (len(ta), st.median(ta), q(ta, .95), max(ta), tz))
tc = [float(r["t_classificacao_us"]) for r in pts if r.get("t_classificacao_us")]
print("t_classificacao_us: mediana %.0f, p95 %.0f, max %.0f" % (st.median(tc), q(tc, .95), max(tc)))
tt = [float(r["t_total_rx_ms"]) for r in pts if r.get("t_total_rx_ms")]
if tt:
    print("t_total_rx_ms: %d pacotes, mediana %.0f, p95 %.0f, max %.0f" % (len(tt), st.median(tt), q(tt, .95), max(tt)))
for campo in ("falhas_leitura", "leituras_invalidas", "congelamentos"):
    vals = [int(float(r[campo])) for r in pts if r.get(campo)]
    if vals:
        print(campo, "primeiro", vals[0], "ultimo", vals[-1], "max", max(vals))

print("\n=== Estado do receptor (status a cada 10 min)")
stt = [r for r in S if r.get("evento") == "status"]
env = conf = 0
ant = None
for r in stt:
    e, c = int(float(r.get("sync_enviados") or 0)), int(float(r.get("sync_confirmados") or 0))
    if ant and e >= ant[0]:
        env += e - ant[0]
        conf += c - ant[1]
    ant = (e, c)
print("horas enviadas %d, confirmadas %d" % (env, conf))
hm = [int(float(r["heap_min"])) for r in stt if r.get("heap_min")]
print("heap_min menor %d" % min(hm))
wr = [float(r["wifi_rssi"]) for r in stt if r.get("wifi_rssi")]
print("wifi_rssi mediana %.0f" % st.median(wr))
