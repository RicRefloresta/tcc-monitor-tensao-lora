# Exporta do InfluxDB as medidas energia, sistema e janela_5min para a pasta
# dados/, em CSV. Le host, organizacao, bucket e token de
# firmware/receptor/src/segredos.h, sem exibi-los.
# Uso: python scripts/exportar_influx.py 2026-10-26T00:00:00Z 2026-11-02T00:00:00Z
import csv, io, json, os, re, sys, urllib.parse, urllib.request

RAIZ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DADOS = os.path.join(RAIZ, "dados")
os.makedirs(DADOS, exist_ok=True)
src = open(os.path.join(RAIZ, "firmware", "receptor", "src", "segredos.h"), encoding="utf-8").read()
g = lambda n: re.search(n + r'\s*=\s*"([^"]+)"', src).group(1)
token, host, org, bucket = g("influxToken"), g("influxHost"), g("influxOrg"), g("influxBucket")


def consulta(flux):
    url = "https://%s/api/v2/query?org=%s" % (host, urllib.parse.quote(org))
    req = urllib.request.Request(url, data=flux.encode(), method="POST")
    req.add_header("Authorization", "Token " + token)
    req.add_header("Content-Type", "application/vnd.flux")
    req.add_header("Accept", "application/csv")
    with urllib.request.urlopen(req, timeout=120) as r:
        texto = r.read().decode()
    linhas, cab = [], None
    for row in csv.reader(io.StringIO(texto)):
        if not row or row[0].startswith("#"):
            continue
        if len(row) > 2 and row[1] == "result" and row[2] == "table":
            cab = row
            continue
        if cab and len(row) == len(cab):
            linhas.append(dict(zip(cab, row)))
    return linhas


inicio, fim = sys.argv[1], sys.argv[2]
for medida in ("energia", "sistema", "janela_5min"):
    ls = consulta(f'from(bucket: "{bucket}") |> range(start: {inicio}, stop: {fim}) '
                  f'|> filter(fn: (r) => r._measurement == "{medida}") '
                  f'|> pivot(rowKey: ["_time"], columnKey: ["_field"], valueColumn: "_value") '
                  f'|> group() |> sort(columns: ["_time"])')
    if not ls:
        print(medida, ": 0 linhas")
        continue
    campos = [c for c in ls[0].keys() if c not in ("", "result", "table", "_start", "_stop", "_measurement")]
    todos = []
    for l in ls:
        for c in l:
            if c not in todos and c not in ("", "result", "table", "_start", "_stop", "_measurement"):
                todos.append(c)
    nome = os.path.join(DADOS, f"{medida}_{inicio[:10]}_{fim[:10]}.csv")
    with open(nome, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=todos, extrasaction="ignore")
        w.writeheader()
        for l in ls:
            w.writerow(l)
    print(medida, ":", len(ls), "linhas ->", os.path.basename(nome))
