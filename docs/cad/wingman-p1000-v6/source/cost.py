"""Keep the original cost link pointed at the current interactive order sheet."""
from pathlib import Path
(Path(__file__).resolve().parents[1]/'Cost.html').write_text("""<!doctype html>
<html lang=en><meta charset=utf-8><meta http-equiv=refresh content="0;url=Quote.html#costs">
<title>R4 · Estimated costs</title><a href="Quote.html#costs">View and edit freight, duty and tax</a></html>""")
