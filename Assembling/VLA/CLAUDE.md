# VLA — note per Claude (MSC Nastran / Patran / pyNastran)

Note operative raccolte il 2026-11-10 durante la prima configurazione. Leggerle prima di
generare, lanciare o post-processare modelli Nastran/Patran.

## Architettura degli script del riflettore (dal 2026-11-17)

- **`antenna_params.m` è l'unico file di input** (funzione che restituisce la struct `p`). Non
  mettere numeri fissi negli script: aggiungere il parametro lì.
- Catena: `antenna_1_geometry.m` → `antenna_2_fem.m` → `antenna_3_check.m` → `antenna_4_sdtlib.m`,
  oppure tutto con `antenna_run_all.m` (~8 min, serve la VPN per Nastran). Lo step 2 rilancia da
  solo lo step 1 se `data/antenna_geometry.mat` non corrisponde ai parametri.
- Funzioni condivise nel pacchetto `+vla` (geometria, mesh, `build_fem`, `write_bdf`,
  `run_nastran`, `read_f06`, `write_compact_f06`, grafica). Nessuna logica duplicata negli script.
- Opzionali: `antenna_fem_verification.m` (posizione nodi/latch, convergenza `nSub`, bracket),
  `antenna_boom_options.m` (3 concetti di boom: uno, tre gambe, traliccio posteriore),
  `antenna_sdt_modes_check.m` (linearize del blocco SDTlib incastrato e libero vs Nastran
  incastrato e libero-libero; usa `simulink/<job>_sdt_pure.slx` dell'utente se esiste).
- Blocco SDTlib "N ports Nastran": con `free = off` P è un ingresso di moto → nessun modo rigido,
  poli = frequenze Nastran incastrate in P. Con `free = on` → 12 poli a zero (6 modi rigidi) e poli
  flessibili = frequenze libere-libere (più alte), ricostruite dai modi incastrati: affidabili fino
  a ~60 % della frequenza dell'ultimo modo incastrato tenuto.
- Gli step iniziano con `clear` ma non chiudono le figure; non usare il nome `p` per altre
  variabili (è la struct dei parametri).
- Vecchi script (`antenna_tiling.m`, `antenna_fem.m`, ...) in `archive/2026-11-17_before_refactor/`.
- Nastran mette la massa delle shell sui nodi anche con laminato sfalsato (`PCOMP Z0` o
  `CQUAD4 ZOFFS`, risultati identici): con i nodi sulla faccia riflettente il CG è ~10 mm davanti
  alla posizione vera. Trascurabile (inerzie 0.03 %).
- `linmod` valuta `ExternalInput` nel workspace base: passare gli ingressi a `sim()` e non
  salvarli nella configurazione del modello.

## Percorsi software

| Software | Percorso |
|---|---|
| MSC Nastran 2022.2 (launcher da usare) | `C:\Program Files\MSC.Software\MSC_Nastran\2022.2\bin\nastran.exe` |
| Nastran RC file (licenza, scratch) | `C:\Program Files\MSC.Software\MSC_Nastran\2022.2\conf\NAST20222.rcf` |
| Patran 2022.2 | `C:\Program Files\MSC.Software\Patran_x64\20222\bin\patran.exe` |
| Python 3.14.4 (unico installato) | `C:\Users\l.sekules\AppData\Local\Programs\Python\Python314\python.exe` |
| Pacchetti Python utente (`--user`) | `C:\Users\l.sekules\AppData\Roaming\Python\Python314\site-packages` |

- `C:\MSC.Software` non esiste.
- Esistono altre copie di Nastran (Patran server mode in `Patran_x64\20222\mscnastran_files\...`
  e Nastran 2023.2 dentro Adams in `Adams\2023_4_1\viewflex\...`): **non** usarle, usare quella sopra.
- Licenza: server di rete `27000@licensec7` (da `NAST20222.rcf`); scratch di default `C:\SCRATCH`.
- Patran è stato solo localizzato, **mai avviato né testato** (licenza non verificata).

## Lanciare Nastran

Aggiornato il 2026-11-16 (dopo l'aggiornamento di Windows alla build 26300):

- **Il launcher va in crash senza `wmic`.** `wmic` è stato rimosso da Windows 11 e il launcher
  (`msc20222\win64i8\nastran.exe`) lo chiama per leggere il nome della CPU: se manca, esce subito
  senza creare `.log`/`.f06` (access violation in `ucrtbase.dll`, visibile nel registro eventi).
  Fino al 10 novembre a volte partiva lo stesso, dal 16 novembre non parte mai.
- **Soluzione in uso:** `tools/nastran_shim/nastran_comspec_shim.exe` (sorgente `.cs` accanto,
  compilabile con il `csc.exe` di Windows). Il launcher esegue i comandi tramite l'interprete
  indicato in `COMSPEC`: lo shim risponde alle chiamate `wmic` interrogando WMI e inoltra tutto
  il resto a `cmd.exe`. Va impostato **solo per il processo di Nastran**:
  ```bash
  cd "<cartella del deck>"
  COMSPEC='C:\...\VLA\tools\nastran_shim\nastran_comspec_shim.exe' \
    "/c/Program Files/MSC.Software/MSC_Nastran/2022.2/bin/nastran.exe" model.bdf scr=yes old=no memory=2gb > run.txt 2>&1
  ```
  Il launcher è sincrono: ritorna a job finito. Alternativa pulita: reinstallare WMIC dalle
  funzionalità facoltative di Windows (serve l'amministratore).
- **Da MATLAB:** `system()` restituisce -1 se la stringa contiene `COMSPEC=`. Scrivere un `.bat`
  (`set "COMSPEC=..."` + chiamata a `nastran.exe`) ed eseguire quello: lo fa `antenna_fem.m`
  (`fem/run_antenna_30m.bat`).
- **Licenza:** server `27000@licensec7` (193.54.120.137), raggiungibile solo dalla rete ISAE o in
  VPN. Senza: `USER FATAL MESSAGE 3060 - AUTHORIZATION ERROR` dopo ~50 s. Verifica rapida:
  `Test-NetConnection licensec7 -Port 27000`.
- **Non** usare `batch=no`: su Windows non è supportato (USER WARNING "keyword not available").
- Da PowerShell il job non partiva (stesso crash): usare Bash o `cmd`.
- I path corti `C:\Users\LBCE3~1.SEK\...` danno problemi a `Set-Location` in PowerShell: usare il
  path lungo `C:\Users\l.sekules\...`.
- Dopo il run: controllare `grep -c FATAL model.f06` (deve essere 0) e leggere i warning nel `.f06`.
- Per avere l'OP2 leggibile da pyNastran mettere `PARAM,POST,-1` nel bulk data.

## Python / pyNastran — COME NON ROMPERE PYTHON DI NUOVO

Stato attuale (funzionante, verificato):
- numpy **2.4.4** (site di sistema), pandas 3.0.2, matplotlib 3.10.8 — tutti OK.
- scipy 1.17.1 e pyNastran **1.4.1** installati nel site **utente** (`--user`).
- `pip check` segnala solo: `pynastran 1.4.1 has requirement numpy<2` → atteso, ignorarlo.

Cosa è successo la prima volta: `pip install --user pyNastran` ha trascinato `numpy<2`, pip ha
compilato numpy 1.26.4 da sorgente per Python 3.14 e quella build è **rotta**
(`OverflowError: cannot convert longdouble infinity to integer` all'import). Essendo nel site
utente, oscurava il numpy 2.x di sistema e ha rotto anche pandas & co. Risolto con
`python -m pip uninstall -y numpy` (rimuove solo la copia utente).

Regole:
1. **Mai** `pip install pyNastran` / `pip install --upgrade pyNastran` senza `--no-deps`.
   Mai installare/forzare `numpy<2` su questo Python 3.14.
2. Prima di installare qualunque cosa che dipenda da numpy, fare `--dry-run` e controllare che
   non voglia cambiare numpy.
3. Se numpy si rompe di nuovo: `python -m pip uninstall -y numpy` e verificare con
   `python -c "import numpy, pandas; print(numpy.__version__, numpy.__file__)"`
   (deve puntare a `...\Python314\Lib\site-packages`).
4. Soluzioni pulite, solo se l'utente le approva: pyNastran dev da GitHub (supporta numpy 2,
   installazione bloccata dai permessi la prima volta), oppure un venv con Python 3.12 + numpy 1.26.

### Usare pyNastran 1.4.1 con numpy 2 (shim obbligatorio)

pyNastran 1.4.1 usa alias rimossi in numpy 2 (`np.in1d`, ...). In **ogni** script, prima
dell'import di pyNastran:

```python
import numpy as np
for old, new in {"in1d": np.isin, "product": np.prod, "cumproduct": np.cumprod,
                 "alltrue": np.all, "sometrue": np.any, "row_stack": np.vstack,
                 "trapz": getattr(np, "trapezoid", None)}.items():
    if not hasattr(np, old) and new is not None:
        setattr(np, old, new)

from pyNastran.bdf.bdf import BDF        # read_bdf(..., xref=True) -> OK
from pyNastran.op2.op2 import read_op2   # read_op2(..., build_dataframe=False) -> OK
```

Testati con lo shim: lettura BDF con xref, lettura OP2 (displacements, spc_forces).
Altre parti (GUI, writer, OP4, ecc.) **non testate**.

## Test di riferimento già superato

Trave a sbalzo, 10 CBAR, L = 1000 mm, sezione 20×20 mm (A = 400, I = 13333.33, J = 22496),
E = 210000 MPa, ν = 0.3, P = 100 N in punta (unità N–mm–MPa), SOL 101:
- UZ punta Nastran = −11.904765 mm vs PL³/3EI = 11.904765 mm (errore 0 alle cifre stampate);
  tutti i nodi coincidono con w(x) = Px²(3L−x)/(6EI); reazioni 100 N e 1e5 N·mm.
- Formato BDF usato: free-field con virgole, `SPC1,1,123456,1`, `FORCE,1,11,0,100.,0.,0.,-1.`,
  CBAR con vettore di orientamento `0.,1.,0.`, `PBAR` senza K1/K2 (taglio rigido = Euler-Bernoulli).
- I file del test erano nello scratchpad temporaneo della sessione (non conservati nel repo).
