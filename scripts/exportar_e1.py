# Exporta do InfluxDB os dados do ensaio E1 (ambiente ensaio_anomalias) para a
# pasta dados/, em CSV. Le host, organizacao, bucket e token de
# firmware/receptor/src/segredos.h, sem exibi-los.
# Uso: python scripts/exportar_e1.py <inicio RFC3339 UTC> <fim RFC3339 UTC>
import csv
import io
import os
import re
import sys
import urllib.parse
import urllib.request

RAIZ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DADOS = os.path.join(RAIZ, "dados")
os.makedirs(DADOS, exist_ok=True)
src = open(os.path.join(RAIZ, "firmware", "receptor", "src", "segredos.h"), encoding="utf-8").read()


def g(nome):
    return re.search(nome + r'\s*(?:\[\]\s*)?=\s*"([^"]+)"', src).group(1)


token, host, org, bucket = g("influxToken"), g("influxHost"), g("influxOrg"), g("influxBucket")
if host.startswith("http"):
    host = host.split("//")[1]
FORA = ("", "result", "table", "_start", "_stop", "_measurement")


def consulta(flux):
    req = urllib.request.Request("https://%s/api/v2/query?org=%s" % (host, urllib.parse.quote(org)),
                                 data=flux.encode(), method="POST")
    req.add_header("Authorization", "Token " + token)
    req.add_header("Content-Type", "application/vnd.flux")
    req.add_header("Accept", "application/csv")
    with urllib.request.urlopen(req, timeout=120) as r:
        txt = r.read().decode("utf-8", "replace")
    out = []
    for bloco in re.split(r"\r?\n\r?\n", txt):
        if bloco.strip():
            out += list(csv.DictReader(io.StringIO(bloco)))
    return sorted(out, key=lambda r: r.get("_time", ""))


inicio, fim = sys.argv[1], sys.argv[2]
for medida in ("ensaio", "ensaio_resultado", "notificacao", "sistema"):
    ls = consulta(f'from(bucket: "{bucket}") |> range(start: {inicio}, stop: {fim}) '
                  f'|> filter(fn: (r) => r._measurement == "{medida}") '
                  '|> pivot(rowKey:["_time"], columnKey:["_field"], valueColumn:"_value")')
    campos = []
    for linha in ls:
        for c in linha:
            if c not in campos and c not in FORA:
                campos.append(c)
    nome = os.path.join(DADOS, f"e1_{medida}_{inicio[:10]}.csv")
    with open(nome, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=campos, extrasaction="ignore")
        w.writeheader()
        w.writerows(ls)
    print(medida, ":", len(ls), "linhas ->", os.path.basename(nome), campos)
