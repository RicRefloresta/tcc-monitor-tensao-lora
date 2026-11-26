"""Complemento do E1 (sugestao da banca, 24/11/2026): fracao das notificacoes em ate 10 s e origem dos maximos.
Usa as mesmas definicoes de tabela_e1.py. Uso: python scripts/analisar_e1_latencia.py (le os CSVs do E1 em dados/)"""
import csv
import os
import statistics as st
from datetime import datetime, timedelta

DADOS = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "dados")
T0 = "2026-11-07T14:42:00Z"


def ler(m):
    return [r for r in csv.DictReader(open(os.path.join(DADOS, f"e1_{m}_2026-11-07.csv"), encoding="utf-8")) if r["_time"] >= T0]


E, R, N = ler("ensaio"), ler("ensaio_resultado"), ler("notificacao")
por_seq = {int(r["seq"]): r for r in E}
tel = {int(n["seq"]): n for n in N if n["canal"] == "telegram"}
det, total, imed = [], [], []
for r in R:
    s, c = int(r["seq_evento"]), int(r["esperado"])
    if s + 1 not in por_seq:
        continue
    resto = float(r["atraso_fila_ms"]) + float(por_seq[s + 1]["t_tx_anterior_ms"]) + float(tel[s]["total_ms"])
    det.append(resto)
    total.append(float(r["atraso_deteccao_ms"]) + resto)
    if c not in (8, 10):
        imed.append(float(r["atraso_deteccao_ms"]) + resto)
for nome, xs in (("da deteccao ao aceite", det), ("do inicio da fase, 8 classes imediatas", imed), ("do inicio da fase, 10 classes", total)):
    print(f"{nome}: n={len(xs)} | ate 10 s: {sum(x <= 10000 for x in xs)} ({100 * sum(x <= 10000 for x in xs) / len(xs):.1f}%)"
          f" | ate 5 s: {sum(x <= 5000 for x in xs)} | max {max(xs) / 1000:.1f} s")

loc = lambda t: datetime.fromisoformat(t.replace("Z", "+00:00")).replace(tzinfo=None) - timedelta(hours=3)
Ns = sorted(N, key=lambda n: (n["_time"], n["canal"] != "telegram"))
tt = [n for n in Ns if n["canal"] == "telegram"]
print("\nTelegram: espera na fila > 3 s:")
for n in tt:
    if float(n["espera_ms"]) > 3000:
        print(f"  {loc(n['_time']):%H:%M:%S} seq {n['seq']} espera {float(n['espera_ms']) / 1000:.1f} s dur {float(n['dur_ms']) / 1000:.1f} s")
print("\nTelegram: duracao do envio > 4 s:")
for n in tt:
    if float(n["dur_ms"]) > 4000:
        print(f"  {loc(n['_time']):%H:%M:%S} seq {n['seq']} dur {float(n['dur_ms']) / 1000:.1f} s espera {float(n['espera_ms']) / 1000:.1f} s status {n['status']}")
d = [float(n["dur_ms"]) for n in tt]
print(f"\ndur_ms Telegram: mediana {st.median(d):.0f} | > 5 s: {sum(x > 5000 for x in d)} | max {max(d):.0f}")
mx = max(tt, key=lambda n: float(n["total_ms"]))
t_mx = datetime.fromisoformat(mx["_time"][:19])
print("\nTrabalhos da fila nos 40 s antes do maximo (seq", mx["seq"], "):")
for n in Ns:
    t = datetime.fromisoformat(n["_time"][:19])
    if t_mx - timedelta(seconds=40) <= t <= t_mx + timedelta(seconds=2):
        print(f"  {loc(n['_time']):%H:%M:%S} {n['canal']:8s} seq {n['seq']:>4s} espera {float(n['espera_ms']) / 1000:5.1f} s dur {float(n['dur_ms']) / 1000:5.1f} s total {float(n['total_ms']) / 1000:5.1f} s")
