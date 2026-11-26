"""Recontagem das notificacoes do E5 com filtros propostos (sugestao da banca, 24/11/2026).

Simula o limite de uma mensagem do Telegram por minuto do receptor (RN08, INTERVALO_MIN_TELEGRAM) sobre os pacotes
de alerta do E5 e repete a simulacao com filtros que deixam na notificacao imediata so os alertas uteis:
  F1: frequencia so com a media de 10 s abaixo de 59,6 Hz ou acima de 60,4 Hz (faixa de 59,9 a 60,1 Hz mais a
      exatidao de +-0,3 Hz do modulo);
  F2: fator de potencia baixo fora da notificacao imediata (descreve a carga, nao a tensao);
  F3: variacao abrupta de corrente fora da notificacao imediata.
Os alertas filtrados continuam no banco, no broker e no arquivo diario. Uso: python scripts/recontar_alertas_e5.py (le dados/, grava dados/recontagem_alertas_e5.json)
"""
import csv
import json
import os
from collections import Counter
from datetime import datetime, timedelta

DADOS = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "dados")
loc = lambda t: datetime.fromisoformat(t.replace("Z", "+00:00")).replace(tzinfo=None) - timedelta(hours=3)
A, B = datetime(2026, 10, 26), datetime(2026, 11, 2)
R = csv.DictReader(open(os.path.join(DADOS, "energia_2026-10-26_2026-11-02.csv"), encoding="utf-8"))
P = sorted((r for r in R if r.get("seq") and A <= loc(r["_time"]) < B), key=lambda r: r["_time"])
EV = [r for r in P if r["evento"] in ("1", "1.0", "true") and r["alerta"] != "OK"]


def telegram(eventos):
    """Uma mensagem por minuto: o evento so gera mensagem se a anterior saiu ha pelo menos 60 s."""
    ult, por = None, Counter()
    for r in eventos:
        t = loc(r["_time"])
        if ult is None or (t - ult).total_seconds() >= 60:
            ult = t
            por[r["alerta"]] += 1
    return por


f1 = lambda r: not (r["alerta"] == "FREQ_PERT" and 59.6 <= float(r["frequencia_media"]) <= 60.4)
f2 = lambda r: r["alerta"] != "FP_BAIXO"
f3 = lambda r: r["alerta"] != "DELTA_I"
uteis = lambda r: r["alerta"] not in ("FP_BAIXO", "DELTA_I") and f1(r)
cenarios = [("Regra atual (RN08)", EV),
            ("F1", [r for r in EV if f1(r)]),
            ("F1 e F2", [r for r in EV if f1(r) and f2(r)]),
            ("F1, F2 e F3", [r for r in EV if f1(r) and f2(r) and f3(r)])]
saida = []
for nome, evs in cenarios:
    por = telegram(evs)
    n = sum(por.values())
    linha = dict(cenario=nome, eventos=len(evs), mensagens=n, por_dia=round(n / 7, 2), por_classe=dict(por),
                 uteis_notificados=sum(v for k, v in por.items() if k not in ("FP_BAIXO", "DELTA_I", "FREQ_PERT")))
    saida.append(linha)
    print(linha)
print("eventos de alerta:", len(EV), dict(Counter(r["alerta"] for r in EV)))
print("alertas uteis no E5:", [(str(loc(r["_time"])), r["alerta"], r["descricao"]) for r in EV if uteis(r)])
json.dump(saida, open(os.path.join(DADOS, "recontagem_alertas_e5.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1)
