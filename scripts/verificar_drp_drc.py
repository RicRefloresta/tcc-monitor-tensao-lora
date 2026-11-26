"""Verificacao do calculo de DRP e DRC com dados semissinteticos (sugestao da banca, 24/11/2026).

Parte das 2.016 janelas reais do E5 e injeta, em intervalos de 10 minutos escolhidos, amostras de
tensao em faixas conhecidas. Cada cenario passa por dois caminhos:

  A) o caminho do sistema: amostras em float32 com resolucao de 0,1 V, como o PZEM entrega, acumuladas
     como no firmware do transmissor (soma dos quadrados em double, Quadro 22), valor eficaz da janela
     gravado com uma casa decimal (snprintf "%.1f"), pares de janelas pela Equacao (9) e faixas e
     indicadores calculados exatamente como em scripts/analisar_e5.py;
  B) um calculo independente e exato: valor eficaz do intervalo de 10 minutos direto das amostras,
     em aritmetica racional (fractions), e classificacao pela comparacao dos quadrados com os limites
     do PRODIST para 220 V (adequada 202 <= TL <= 231; precaria 191 <= TL < 202 ou 231 < TL <= 233;
     critica TL < 191 ou TL > 233).

O valor esperado de DRP e DRC e conhecido de antemao pela construcao de cada cenario.
Uso: python scripts/verificar_drp_drc.py  (le dados/, grava dados/verificacao_drp_drc.json; requer numpy)
"""
import csv
import json
import math
import os
import random
import struct

import numpy as np
from collections import Counter
from fractions import Fraction

DADOS = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "dados")
J = sorted(csv.DictReader(open(os.path.join(DADOS, "janela_5min_2026-10-26_2026-11-02.csv"), encoding="utf-8")),
           key=lambda r: r["_time"])
assert len(J) == 2016
N_REAL = [int(r["amostras"]) for r in J]
V_REAL = [float(r["v_rms"]) for r in J]
LIMITES = (191, 202, 231, 233)


def f32(x):
    """Tensao como o firmware a obtem: registro inteiro em decimos de volt dividido por 10.0f (float32)."""
    return float(np.float32(round(float(x) * 10)) / np.float32(10.0))


# ---------- caminho A: o mesmo do sistema ----------
def janela_firmware(amostras_dec):
    """Acumulacao do firmware (Quadro 22): tensao em float32, soma dos quadrados em double, '%.1f'."""
    soma = 0.0
    for v in amostras_dec:
        t = f32(v)
        soma += t * t
    return float("%.1f" % math.sqrt(soma / len(amostras_dec))), len(amostras_dec)


def calculo_sistema(janelas):
    """Copia literal das linhas 37 a 46 de scripts/analisar_e5.py."""
    n = [j[1] for j in janelas]
    vr = [j[0] for j in janelas]
    v10 = [((n[k] * vr[k] ** 2 + n[k + 1] * vr[k + 1] ** 2) / (n[k] + n[k + 1])) ** 0.5 for k in range(0, len(janelas) - 1, 2)]
    faixa = lambda v: "adequada" if 202 <= v <= 231 else ("precaria" if 191 <= v < 202 or 231 < v <= 233 else "critica")
    cont = Counter(faixa(v) for v in v10)
    perto = sum(1 for v in v10 if any(abs(v - l) < 1.1 for l in LIMITES))
    return [faixa(v) for v in v10], 100 * cont["precaria"] / len(v10), 100 * cont["critica"] / len(v10), perto


# ---------- caminho B: independente e exato ----------
def faixa_exata(soma_q, n):
    """Classifica pelo quadrado do valor eficaz, TL^2 = soma_q / n, sem raiz nem ponto flutuante."""
    q = soma_q / n
    if Fraction(202) ** 2 <= q <= Fraction(231) ** 2:
        return "adequada"
    if Fraction(191) ** 2 <= q < Fraction(202) ** 2 or Fraction(231) ** 2 < q <= Fraction(233) ** 2:
        return "precaria"
    return "critica"


def calculo_independente(intervalos):
    """intervalos: lista de listas de amostras decimais (strings com uma casa) de cada intervalo de 10 min."""
    classes, perto = [], 0
    for amostras in intervalos:
        soma = sum(c * Fraction(a) ** 2 for a, c in Counter(amostras).items())
        classes.append(faixa_exata(soma, len(amostras)))
        tl = math.sqrt(soma / len(amostras))
        perto += any(abs(tl - l) < 1.1 for l in LIMITES)
    c = Counter(classes)
    return classes, 100 * c["precaria"] / len(classes), 100 * c["critica"] / len(classes), perto


# ---------- montagem dos cenarios ----------
def base():
    """Cada janela real vira n amostras iguais ao seu valor eficaz registrado (resolucao de 0,1 V)."""
    return [["%.1f" % V_REAL[k]] * N_REAL[k] for k in range(2016)]


def uniforme(rng, a, b, n):
    return ["%.1f" % (rng.randint(round(a * 10), round(b * 10)) / 10) for _ in range(n)]


def aplicar(amostras, intervalo, gerador):
    """Substitui as amostras das duas janelas do intervalo de 10 min (janelas 2i e 2i+1)."""
    for k in (2 * intervalo, 2 * intervalo + 1):
        amostras[k] = gerador(N_REAL[k])


def rodar(nome, amostras, esperado_drp, esperado_drc, esperado_perto=None):
    janelas = [janela_firmware(a) for a in amostras]
    ca, drp_a, drc_a, perto_a = calculo_sistema(janelas)
    intervalos = [amostras[2 * i] + amostras[2 * i + 1] for i in range(1008)]
    cb, drp_b, drc_b, perto_b = calculo_independente(intervalos)
    difere = [i for i in range(1008) if ca[i] != cb[i]]
    r = dict(cenario=nome, drp_esperado=round(esperado_drp, 3), drp_sistema=round(drp_a, 3),
             drp_independente=round(drp_b, 3), drc_esperado=round(esperado_drc, 3), drc_sistema=round(drc_a, 3),
             drc_independente=round(drc_b, 3), intervalos_divergentes=len(difere),
             perto_sistema=perto_a, perto_independente=perto_b, perto_esperado=esperado_perto)
    if difere:
        r["exemplos_divergentes"] = [(i, ca[i], cb[i], "%.4f" % math.sqrt(sum(Fraction(a) ** 2 for a in intervalos[i]) / len(intervalos[i])))
                                     for i in difere[:6]]
    print(json.dumps(r, ensure_ascii=False))
    return r


rng = random.Random(2026)
resultados = []

# S0: dados reais do E5, sem injecao
resultados.append(rodar("S0 dados reais do E5", base(), 0, 0, 0))

# S1: 30 intervalos precarios (2,98%) e 5 criticos (0,50%), abaixo dos limites de 3% e 0,5%
#     15 precarios baixos em bloco continuo (29/10, das 18h00 as 20h30), 15 precarios altos espalhados,
#     3 criticos baixos e 2 criticos altos espalhados
def cenario_precario_critico(n_prec, n_crit, semente):
    r = random.Random(semente)
    a = base()
    bloco = list(range(3 * 144 + 108, 3 * 144 + 108 + n_prec // 2))  # dia 29/10 comeca no intervalo 432; 18h = +108
    livres = [i for i in range(1008) if i not in bloco]
    outros = r.sample(livres, (n_prec - len(bloco)) + n_crit)
    for i in bloco:
        aplicar(a, i, lambda n: uniforme(r, 195.0, 201.0, n))
    for i in outros[:n_prec - len(bloco)]:
        aplicar(a, i, lambda n: uniforme(r, 231.5, 232.5, n))
    for j, i in enumerate(outros[n_prec - len(bloco):]):
        if j % 2 == 0:
            aplicar(a, i, lambda n: uniforme(r, 180.0, 189.0, n))
        else:
            aplicar(a, i, lambda n: uniforme(r, 234.0, 238.0, n))
    return a


resultados.append(rodar("S1 30 precarios e 5 criticos", cenario_precario_critico(30, 5, 1), 100 * 30 / 1008, 100 * 5 / 1008))
resultados.append(rodar("S2 31 precarios e 6 criticos", cenario_precario_critico(31, 6, 2), 100 * 31 / 1008, 100 * 6 / 1008))

# S3: valores exatamente nos limites e a 0,1 V deles, 3 intervalos de cada
casos = {"202.0": "adequada", "201.9": "precaria", "231.0": "adequada", "231.1": "precaria",
         "233.0": "precaria", "233.1": "critica", "191.0": "precaria", "190.9": "critica"}
a = base()
pos = rng.sample(range(1008), 3 * len(casos))
for k, (valor, _) in enumerate(sorted(casos.items())):
    for i in pos[3 * k:3 * k + 3]:
        aplicar(a, i, lambda n, v=valor: [v] * n)
n_prec = 3 * sum(1 for c in casos.values() if c == "precaria")
n_crit = 3 * sum(1 for c in casos.values() if c == "critica")
resultados.append(rodar("S3 valores nos limites", a, 100 * n_prec / 1008, 100 * n_crit / 1008, 3 * len(casos)))

# S4: intervalos com so uma das janelas alterada ou com alteracao parcial; o esperado vem do calculo exato
a = base()
pos = rng.sample(range(1008), 20)
for i in pos[:10]:   # 5 min a 196 V e 5 min com o valor real: o intervalo de 10 min tende a ficar adequado
    a[2 * i] = ["196.0"] * N_REAL[2 * i]
for i in pos[10:]:   # 2 min a 185 V em cada janela e o restante com o valor real
    for k in (2 * i, 2 * i + 1):
        m = N_REAL[k] * 2 // 5
        a[k] = ["185.0"] * m + a[k][m:]
intervalos = [a[2 * i] + a[2 * i + 1] for i in range(1008)]
_, drp_e, drc_e, perto_e = calculo_independente(intervalos)
resultados.append(rodar("S4 alteracao em parte do intervalo", a, drp_e, drc_e, perto_e))

json.dump(resultados, open(os.path.join(DADOS, "verificacao_drp_drc.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1)
