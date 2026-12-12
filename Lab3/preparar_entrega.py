"""
Prepara a pasta de entrega do Lab 3 (Lab3/entrega/) a partir do repositório.

Uso (a partir de Lab3/):
    python preparar_entrega.py          # atualiza entrega/ e cria gr37_lab3.zip

Copia só o que é preciso para reproduzir o relatório: o PDF compilado, o
código, os dados dos ensaios, os resultados (parâmetros e figuras), o modelo
do suporte e os dois ficheiros do Lab 2 de que o código depende. O README.md
da entrega é mantido à mão em entrega/README.md e não é tocado.

Avisa se o relatório ainda tiver pontos por preencher (\\todo).
"""
import re
import shutil
import subprocess
import zipfile
from pathlib import Path

AQUI = Path(__file__).resolve().parent
ENTREGA = AQUI / "entrega"
NOME = "gr37_lab3"
RELATORIO = AQUI / "report" / "ROB_LAB3_Report"
PDF = "Relatorio_Lab3_Grupo37.pdf"

# Código: tudo o que está em src/, menos o que não entra no relatório.
FORA_SRC = {"ver_soco.py", "README.md"}
RESULTADOS = ["real", "mao", "t5", "t6"]
LAB2_SRC = ["config.py", "kinematics.py"]          # cinemática direta do robô
IGNORAR = shutil.ignore_patterns("__pycache__", ".DS_Store", "*.pyc")


def ficheiros_git(pasta):
    """Ficheiros de `pasta` que estão no repositório (deixa de fora dados simulados e planos)."""
    r = subprocess.run(["git", "ls-files", pasta], cwd=AQUI, capture_output=True, text=True, check=True)
    return [f for f in r.stdout.splitlines() if f]


def copia(origem, destino):
    destino.parent.mkdir(parents=True, exist_ok=True)
    shutil.copy2(origem, destino)


def por_fazer():
    """Pontos \\todo nas secções que entram no relatório."""
    principal = (RELATORIO / "main.tex").read_text(encoding="utf-8")
    secoes = re.findall(r"^\\input\{(secoes/\w+)\}", principal, flags=re.M)
    return [s for s in secoes if "\\todo{" in (RELATORIO / f"{s}.tex").read_text(encoding="utf-8")]


def main():
    for sub in ("src", "data", "resultados", "modelos", "Lab2"):
        shutil.rmtree(ENTREGA / sub, ignore_errors=True)
    ENTREGA.mkdir(exist_ok=True)

    copia(RELATORIO / "main.pdf", ENTREGA / PDF)
    copia(AQUI / "requirements.txt", ENTREGA / "requirements.txt")

    for f in sorted((AQUI / "src").rglob("*")):
        if f.is_file() and f.suffix in (".py", ".ino") and f.name not in FORA_SRC:
            copia(f, ENTREGA / f.relative_to(AQUI))
    for f in ficheiros_git("data"):
        copia(AQUI / f, ENTREGA / f)
    for sub in RESULTADOS:
        shutil.copytree(AQUI / "resultados" / sub, ENTREGA / "resultados" / sub, ignore=IGNORAR)
    shutil.copytree(AQUI / "modelos" / "suporte_imu", ENTREGA / "modelos" / "suporte_imu", ignore=IGNORAR)
    for f in LAB2_SRC:
        copia(AQUI.parent / "Lab2" / "src" / f, ENTREGA / "Lab2" / "src" / f)
    shutil.copytree(AQUI.parent / "Lab2" / "models" / "lite6", ENTREGA / "Lab2" / "models" / "lite6",
                    ignore=IGNORAR)

    destino = AQUI / f"{NOME}.zip"
    with zipfile.ZipFile(destino, "w", zipfile.ZIP_DEFLATED, compresslevel=9) as z:
        for f in sorted(ENTREGA.rglob("*")):
            if f.is_file() and f.name != ".DS_Store" and "__pycache__" not in f.parts:
                z.write(f, Path(NOME) / f.relative_to(ENTREGA))

    n = sum(1 for f in ENTREGA.rglob("*") if f.is_file())
    print(f"  entrega atualizada em {ENTREGA} ({n} ficheiros)")
    print(f"  zip: {destino} ({destino.stat().st_size / 1e6:.1f} MB)")
    if not (ENTREGA / "README.md").exists():
        print("  ATENÇÃO: falta o entrega/README.md (é mantido à mão)")
    falta = por_fazer()
    if falta:
        print("  ATENÇÃO: o relatório ainda tem pontos por preencher em: " + ", ".join(falta))


if __name__ == "__main__":
    main()
