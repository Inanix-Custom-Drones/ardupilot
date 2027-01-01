#!/usr/bin/env python3
"""
Compile et publie une version maison d ArduPilot (tag du type Copter-4.7.3-inanix1).
Appele par .gitea/workflows/fork-version.yml. Bibliotheque standard seulement.

  version_fork.py compiler   compile VERSION pour les cartes de FIRMWARES (une ligne « vehicule : cartes »), dans version/
                             un tag Copter-... compile les lignes copter et heli, un tag Plane-... la ligne plane, etc.
  version_fork.py publier    joint version/* a la release Gitea, puis a une release GitHub si elle est configuree
"""
import glob, hashlib, json, os, re, shutil, subprocess, sys, time, urllib.error, urllib.parse, urllib.request

VERSION = os.environ.get("VERSION", "")
SORTIE = "version"
# prefixe du tag : (cible waf, dossier des sources, nom du binaire)
VEHICULES = {
    "copter": ("copter", "ArduCopter", "arducopter"),
    "heli": ("heli", "ArduCopter", "arducopter-heli"),
    "plane": ("plane", "ArduPlane", "arduplane"),
    "rover": ("rover", "Rover", "ardurover"),
    "sub": ("sub", "ArduSub", "ardusub"),
    "tracker": ("antennatracker", "AntennaTracker", "antennatracker"),
}

def stop(msg):
    print(f"ERREUR : {msg}")
    sys.exit(1)

def compiler():
    m = re.match(r"^([A-Za-z]+)-(\d+(?:\.\d+)+)-([A-Za-z]\w*)$", VERSION)
    if not m:
        stop(f"'{VERSION}' n est pas un nom de version maison (attendu : Copter-4.7.3-inanix1)")
    prefixe, numero, suffixe = m.groups()
    # ArduPilot ne publie pas de tag Heli : ce firmware sort du meme code et du meme tag que Copter
    attendus = {"copter": ["copter", "heli"], "ardusub": ["sub"]}.get(prefixe.lower(), [prefixe.lower()])
    cartes = {}
    for ligne in re.split(r"[\n;]", os.environ.get("FIRMWARES", "")):
        ligne = ligne.split("#", 1)[0].strip()
        if not ligne:
            continue
        nom, _, liste = ligne.partition(":")
        nom = nom.strip().lower()
        if nom not in VEHICULES:
            stop(f"FIRMWARES : vehicule '{nom}' inconnu ({', '.join(VEHICULES)})")
        cartes.setdefault(nom, []).extend(liste.replace(",", " ").split())
    if not cartes and os.environ.get("CARTES"):      # ancien reglage : une seule liste de cartes, pour le vehicule du tag
        cartes = {attendus[0]: os.environ["CARTES"].replace(",", " ").split()}
    travail = [(v, c) for v in attendus for c in dict.fromkeys(cartes.get(v, []))]
    if not travail:
        stop(f"aucune carte pour {' ou '.join(attendus)} dans FIRMWARES")
    shutil.rmtree(SORTIE, ignore_errors=True)
    os.makedirs(SORTIE)
    extra = os.path.abspath(os.path.join(SORTIE, "extra_hwdef.dat"))
    for vehicule, carte in travail:
        cible, dossier, binaire = VEHICULES[vehicule]
        fw = re.search(r'#define\s+THISFIRMWARE\s+"([^"]+)"', open(f"{dossier}/version.h").read())
        if not fw or not fw.group(1).endswith(f"V{numero}"):
            stop(f"{dossier}/version.h annonce '{fw.group(1) if fw else '?'}', pas la version {numero} : le tag n est pas sur le bon commit")
        nom = f"{fw.group(1)}-{suffixe}"
        with open(extra, "w") as fh:      # mecanisme prevu par ArduPilot : le nom apparait dans la station sol et dans les journaux de vol
            fh.write(f'define AP_CUSTOM_FIRMWARE_STRING "{nom}"\n')
        print(f"=== {nom} ({vehicule}) pour {carte}", flush=True)
        subprocess.run(["./waf", "configure", "--board", carte, f"--extra-hwdef={extra}"], check=True)
        subprocess.run(["./waf", cible], check=True)
        base = f"build/{carte}/bin/{binaire}"
        image = next((p for p in (base + ".bin", base) if os.path.isfile(p)), None)
        if not image or nom.encode() not in open(image, "rb").read():
            stop(f"le nom '{nom}' est absent du firmware {vehicule} {carte}")
        copies = 0
        for fin in (".apj", "_with_bl.hex"):
            if os.path.isfile(base + fin):
                shutil.copy(base + fin, f"{SORTIE}/{VERSION}_{'heli_' if vehicule == 'heli' else ''}{carte}{fin}")
                copies += 1
        if not copies:
            stop(f"aucun firmware produit pour {vehicule} {carte}")
    os.remove(extra)
    with open(f"{SORTIE}/SHA256SUMS.txt", "w") as fh:
        for p in sorted(glob.glob(f"{SORTIE}/{VERSION}_*")):
            fh.write(f"{hashlib.sha256(open(p, 'rb').read()).hexdigest()}  {os.path.basename(p)}\n")
    print(open(f"{SORTIE}/SHA256SUMS.txt").read())

def appel(methode, url, jeton, donnees=None, type_=None, tolere=()):
    """Requete HTTP JSON. Retourne (code, reponse). Les codes de `tolere` ne sont pas des erreurs."""
    entetes = {"Authorization": f"token {jeton}", "Accept": "application/json", "User-Agent": "version-fork"}
    if isinstance(donnees, dict):
        donnees, type_ = json.dumps(donnees).encode(), "application/json"
    if type_:
        entetes["Content-Type"] = type_
    for essai in range(3):
        try:
            with urllib.request.urlopen(urllib.request.Request(url, data=donnees, headers=entetes, method=methode), timeout=300) as r:
                txt = r.read()
                return r.status, (json.loads(txt) if txt.strip() else {})
        except urllib.error.HTTPError as e:
            if e.code in tolere:
                return e.code, {}
            if e.code < 500 or essai == 2:
                stop(f"{methode} {url} : HTTP {e.code} {e.read()[:300].decode('utf-8', 'replace')}")
        except urllib.error.URLError as e:
            if essai == 2:
                stop(f"{methode} {url} : {e.reason}")
        time.sleep(PAUSE)

PAUSE = float(os.environ.get("PAUSE", "10"))

def publier():
    fichiers = sorted(glob.glob(f"{SORTIE}/*"))
    if len(fichiers) < 2:
        stop("rien a publier : lancez d abord 'compiler'")
    commit = subprocess.run(["git", "rev-parse", "HEAD"], capture_output=True, text=True, check=True).stdout.strip()
    tag = urllib.parse.quote(VERSION, safe="")

    # --- Gitea : la release est creee par le scanner juste apres le tag ; sinon (tag pose a la main), on la cree
    api = f"{os.environ['GITHUB_SERVER_URL'].rstrip('/')}/api/v1/repos/{os.environ['GITHUB_REPOSITORY']}"
    jeton = os.environ["JETON"]
    for _ in range(6):
        code, rel = appel("GET", f"{api}/releases/tags/{tag}", jeton, tolere=(404,))
        if code == 200:
            break
        time.sleep(PAUSE)
    else:
        _, rel = appel("POST", f"{api}/releases", jeton, {"tag_name": VERSION, "name": VERSION, "body": f"Version maison `{VERSION}`."})
    for f in fichiers:
        nom = os.path.basename(f)
        for a in rel.get("assets") or []:
            if a.get("name") == nom:
                appel("DELETE", f"{api}/releases/{rel['id']}/assets/{a['id']}", jeton)
        limite = "----version-fork-" + hashlib.sha256(nom.encode()).hexdigest()[:16]
        corps = (f'--{limite}\r\nContent-Disposition: form-data; name="attachment"; filename="{nom}"\r\n'
                 "Content-Type: application/octet-stream\r\n\r\n").encode() + open(f, "rb").read() + f"\r\n--{limite}--\r\n".encode()
        appel("POST", f"{api}/releases/{rel['id']}/assets?name={urllib.parse.quote(nom)}", jeton, corps, f"multipart/form-data; boundary={limite}")
        print(f"Gitea : {nom}")

    # --- GitHub : le miroir push de Gitea envoie le tag, mais pas la release ni ses fichiers
    depot, gh = os.environ.get("GH_DEPOT", "").strip().strip("/"), os.environ.get("GH_JETON", "").strip()
    if depot.lower() in ("aucun", "non", "none"):
        print("GitHub : publication desactivee (FORK_GITHUB_REPO = aucun)")
        return
    manque = [n for n, v in (("la variable FORK_GITHUB_REPO (ex. MON_COMPTE/ardupilot)", depot), ("le secret FORK_GITHUB_TOKEN", gh)) if not v]
    if manque:       # echec visible : une etape ignoree en silence laissait croire que tout etait publie
        stop(f"la release Gitea est complete, mais rien n est publie sur GitHub : il manque {' et '.join(manque)}. Gitea > depot > Parametres > "
             "Actions, puis relancez ce job. Pour ne jamais publier sur GitHub : FORK_GITHUB_REPO = aucun")
    depot = re.sub(r"^https?://github\.com/|\.git$", "", depot)
    gapi = f"{os.environ.get('GH_API', 'https://api.github.com').rstrip('/')}/repos/{depot}"
    vu = None
    for _ in range(45):
        code, ref = appel("GET", f"{gapi}/git/ref/tags/{tag}", gh, tolere=(404,))
        if code == 200:
            vu = ref["object"]["sha"]
            if ref["object"]["type"] == "tag":
                vu = appel("GET", f"{gapi}/git/tags/{vu}", gh)[1]["object"]["sha"]
            break
        print("GitHub : le tag n est pas encore arrive par le miroir, j attends...", flush=True)
        time.sleep(PAUSE * 2)
    if vu is None:      # sans tag, GitHub en creerait un sur le mauvais commit : ne jamais publier dans ce cas
        stop(f"le tag {VERSION} n est pas arrive sur GitHub. Gitea > Parametres > Depot > miroir : cochez la synchronisation a chaque push, "
             "puis « Synchroniser maintenant », et relancez ce job")
    if vu != commit:
        stop(f"sur GitHub, le tag {VERSION} vise {vu[:12]} au lieu de {commit[:12]}")
    code, grel = appel("GET", f"{gapi}/releases/tags/{tag}", gh, tolere=(404,))
    if code == 404:
        _, grel = appel("POST", f"{gapi}/releases", gh, {"tag_name": VERSION, "name": VERSION, "body": rel.get("body") or f"Version maison `{VERSION}`."})
    envoi = grel["upload_url"].split("{", 1)[0]
    for f in fichiers:
        nom = os.path.basename(f)
        for a in grel.get("assets") or []:
            if a.get("name") == nom:
                appel("DELETE", f"{gapi}/releases/assets/{a['id']}", gh)
        appel("POST", f"{envoi}?name={urllib.parse.quote(nom)}", gh, open(f, "rb").read(), "application/octet-stream")
        print(f"GitHub : {nom}")
    print(f"GitHub : {grel.get('html_url', 'release publiee')}")

if __name__ == "__main__":
    actions = {"compiler": compiler, "publier": publier}
    if len(sys.argv) != 2 or sys.argv[1] not in actions:
        stop("usage : version_fork.py compiler|publier")
    actions[sys.argv[1]]()
