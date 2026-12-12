#!/usr/bin/env python3
"""Gera docs/references/revisao_literaria.md compatível com Quartz v4 a partir do Zotero."""

from __future__ import annotations

import html
import re
from pathlib import Path
from typing import Any, Dict, List

from pybtex.database import parse_file

ROOT_DIR = Path(__file__).resolve().parent.parent
BIB_PATH = ROOT_DIR / "docs" / "references" / "zotero_library.bib"
OUT_MD_PATH = ROOT_DIR / "docs" / "references" / "revisao_literaria.md"

LATEX_REPLACEMENTS = [
    (r"\\'a", "á"), (r"\\'e", "é"), (r"\\'i", "í"), (r"\\'o", "ó"), (r"\\'u", "ú"),
    (r"\\'A", "Á"), (r"\\'E", "É"), (r"\\'I", "Í"), (r"\\'O", "Ó"), (r"\\'U", "Ú"),
    (r"\\~a", "ã"), (r"\\~o", "õ"), (r"\\~A", "Ã"), (r"\\~O", "Õ"),
    (r"\\^a", "â"), (r"\\^e", "ê"), (r"\\^o", "ô"),
    (r"\\`a", "à"), (r"\\c\{c\}", "ç"), (r"\\c c", "ç"),
    (r"\\&", "&"), (r"\\%", "%"), (r"--", "–"),
]


def clean_latex(text: str) -> str:
    if not text:
        return ""
    cleaned = re.sub(r"\s+", " ", text).strip()
    for pattern, repl in LATEX_REPLACEMENTS:
        cleaned = re.sub(pattern, repl, cleaned)
    return cleaned.replace("{", "").replace("}", "").strip()


def format_authors(entry) -> str:
    persons = entry.persons.get("author", [])
    if not persons:
        return "Autor desconhecido"
    names = []
    for p in persons:
        first = " ".join(p.first_names + p.middle_names).strip()
        last = " ".join(p.prelast_names + p.last_names + p.lineage_names).strip()
        full = f"{last}, {first}" if (last and first) else (last or first or str(p))
        names.append(clean_latex(full))
    return "; ".join(names)


def parse_keywords(raw_kw: str) -> List[str]:
    if not raw_kw:
        return []
    return [clean_latex(t) for t in re.split(r"[,;]", raw_kw) if clean_latex(t)]


def reconstruct_bibtex(citekey: str, entry) -> str:
    skip_keys = {"abstract", "file", "annote"}
    lines = [f"@{entry.type}{{{citekey},"]
    persons = entry.persons.get("author", [])
    if persons:
        lines.append(f"  author = {{{' and '.join(str(p) for p in persons)}}},")
    for k, v in entry.fields.items():
        if k.lower() in skip_keys or not v:
            continue
        val = re.sub(r"\s+", " ", str(v)).strip()
        lines.append(f"  {k} = {{{val}}},")
    lines.append("}")
    return "\n".join(lines)


def load_bib_entries(bib_path: Path) -> List[Dict[str, Any]]:
    if not bib_path.exists() or bib_path.stat().st_size == 0:
        return []

    bib_data = parse_file(str(bib_path))
    items: List[Dict[str, Any]] = []

    for citekey, entry in bib_data.entries.items():
        fields = {k.lower(): v for k, v in entry.fields.items()}
        year_source = fields.get("year") or fields.get("date") or ""
        year_match = re.search(r"\d{4}", clean_latex(year_source))
        year = year_match.group(0) if year_match else "s.d."

        doi = re.sub(
            r"^https?://(dx\.)?doi\.org/",
            "",
            clean_latex(fields.get("doi", "")),
            flags=re.IGNORECASE,
        )
        venue = clean_latex(
            fields.get("journal")
            or fields.get("journaltitle")
            or fields.get("booktitle")
            or fields.get("publisher")
            or fields.get("school")
            or ""
        )

        items.append(
            {
                "id": citekey,
                "type": entry.type.lower(),
                "title": clean_latex(fields.get("title", "Sem título")),
                "authors": format_authors(entry),
                "year": year,
                "venue": venue,
                "doi": doi,
                "url": clean_latex(fields.get("url", "")),
                "abstract": clean_latex(fields.get("abstract", "")),
                "keywords": parse_keywords(fields.get("keywords", "")),
                "bibtex": reconstruct_bibtex(citekey, entry),
            }
        )

    items.sort(
        key=lambda x: (x["year"] if x["year"].isdigit() else "0000", x["title"]),
        reverse=True,
    )
    return items


def build_card_html(item: Dict[str, Any]) -> str:
    esc = html.escape
    citekey = esc(item["id"])
    title = esc(item["title"])
    authors = esc(item["authors"])
    year = esc(item["year"])
    venue = esc(item["venue"])
    entry_type = esc(item["type"])
    abstract = esc(item["abstract"])
    bibtex_raw = esc(item["bibtex"])

    search_blob = esc(
        f"{item['title']} {item['authors']} {item['venue']} {item['year']} "
        f"{item['id']} {' '.join(item['keywords'])} {item['abstract']}".lower()
    )
    kw_attr = esc("|".join(k.lower() for k in item["keywords"]))

    links_html = []
    if item["doi"]:
        doi_esc = esc(item["doi"])
        links_html.append(
            f'<a class="lit-btn lit-btn-primary" href="https://doi.org/{doi_esc}" '
            f'target="_blank" rel="noopener noreferrer">DOI: {doi_esc} ↗</a>'
        )
    elif item["url"]:
        url_esc = esc(item["url"])
        links_html.append(
            f'<a class="lit-btn lit-btn-primary" href="{url_esc}" '
            f'target="_blank" rel="noopener noreferrer">Abrir link ↗</a>'
        )

    links_html.append(
        f'<button type="button" class="lit-btn lit-copy-cite" '
        f'data-copy="[@{citekey}]">Copiar [@{citekey}]</button>'
    )

    tags_html = ""
    if item["keywords"]:
        chips = "".join(f'<span class="lit-tag">{esc(k)}</span>' for k in item["keywords"])
        tags_html = f'<div class="lit-tags">{chips}</div>'

    abstract_html = ""
    if abstract:
        abstract_html = (
            '<details class="lit-details">'
            "<summary>Resumo (Abstract)</summary>"
            f"<p>{abstract}</p>"
            "</details>"
        )

    bibtex_html = (
        '<details class="lit-details">'
        "<summary>BibTeX</summary>"
        f'<pre class="lit-bib-pre"><code>{bibtex_raw}</code></pre>'
        '<button type="button" class="lit-btn lit-copy-bib">Copiar BibTeX</button>'
        "</details>"
    )

    venue_line = f' &bull; <span class="lit-venue">{venue}</span>' if venue else ""

    return (
        f'<article class="lit-card" data-year="{year}" data-tags="{kw_attr}" data-search="{search_blob}">'
        f'<div class="lit-card-header">'
        f'<span class="lit-badge lit-year">{year}</span>'
        f'<span class="lit-badge lit-type">{entry_type}</span>'
        f'<code class="lit-key">@{citekey}</code>'
        f"</div>"
        f'<h3 class="lit-title">{title}</h3>'
        f'<p class="lit-meta"><strong>{authors}</strong>{venue_line}</p>'
        f"{tags_html}"
        f'<div class="lit-actions">{"".join(links_html)}</div>'
        f"{abstract_html}"
        f"{bibtex_html}"
        f"</article>"
    )


def render_markdown(items: List[Dict[str, Any]]) -> str:
    frontmatter = (
        "---\n"
        "title: Revisão Literária (Zotero)\n"
        "description: Biblioteca de referências sincronizada via Better BibTeX.\n"
        "tags:\n"
        "  - revisao-literaria\n"
        "  - zotero\n"
        "  - referencias\n"
        "  - tcc\n"
        "---\n\n"
    )

    if not items:
        return (
            frontmatter
            + "> [!info] Biblioteca ainda vazia\n"
            + "> Exporte sua coleção do Zotero com o plugin **Better BibTeX** "
            + "(opção *Keep updated*) para `docs/references/zotero_library.bib` "
            + "e rode `python3 scripts/generate_lit_page.py`.\n"
        )

    years = sorted({i["year"] for i in items if i["year"].isdigit()}, reverse=True)
    if any(not i["year"].isdigit() for i in items):
        years.append("s.d.")

    all_tags = sorted({k for i in items for k in i["keywords"]}, key=str.lower)
    year_options = ['<option value="">Todos os anos</option>'] + [
        f'<option value="{html.escape(y)}">{html.escape(y)}</option>' for y in years
    ]
    tag_options = ['<option value="">Todas as tags</option>'] + [
        f'<option value="{html.escape(t.lower())}">{html.escape(t)}</option>' for t in all_tags
    ]

    cards_html = "\n".join(build_card_html(item) for item in items)
    min_year = min((y for y in years if y.isdigit()), default="—")
    max_year = max((y for y in years if y.isdigit()), default="—")

    tag_filter_html = ""
    if all_tags:
        tag_filter_html = (
            '<select id="lit-tag-filter" aria-label="Filtrar por tag">'
            f'{"".join(tag_options)}'
            "</select>"
        )

    return (
        frontmatter
        + f"Biblioteca sincronizada automaticamente com `docs/references/zotero_library.bib` via **Better BibTeX**.\n"
        + f"Total de referências indexadas: **{len(items)}** ({min_year}–{max_year}).\n\n"
        + "<style>\n"
        + ".lit-controls{display:flex;flex-wrap:wrap;gap:0.65rem;margin:1rem 0 1.2rem 0;align-items:center;}\n"
        + ".lit-controls input,.lit-controls select{padding:0.5rem 0.75rem;border:1px solid var(--lightgray,#d4d4d4);border-radius:6px;background:var(--light,#fff);color:var(--darkgray,#222);font-size:0.88rem;}\n"
        + ".lit-controls input{flex:1 1 240px;}\n"
        + ".lit-count{font-size:0.84rem;color:var(--gray,#666);margin-bottom:0.85rem;}\n"
        + ".lit-card{border:1px solid var(--lightgray,#ddd);border-left:4px solid var(--secondary,#284b63);border-radius:8px;padding:1rem 1.15rem;margin-bottom:1rem;background:var(--light,#fff);}\n"
        + ".lit-card-header{display:flex;flex-wrap:wrap;gap:0.45rem;align-items:center;margin-bottom:0.4rem;}\n"
        + ".lit-badge{font-size:0.72rem;font-weight:600;padding:0.15rem 0.52rem;border-radius:999px;text-transform:uppercase;}\n"
        + ".lit-year{background:var(--secondary,#284b63);color:var(--light,#fff);}\n"
        + ".lit-type{background:var(--lightgray,#ececec);color:var(--darkgray,#444);}\n"
        + ".lit-key{font-size:0.78rem;color:var(--gray,#666);background:transparent;padding:0;}\n"
        + ".lit-title{margin:0.25rem 0 0.35rem 0 !important;font-size:1.05rem !important;line-height:1.35;color:var(--dark,#111);}\n"
        + ".lit-meta{margin:0 0 0.55rem 0;font-size:0.86rem;color:var(--gray,#555);}\n"
        + ".lit-meta strong{color:var(--darkgray,#222);}\n"
        + ".lit-venue{font-style:italic;}\n"
        + ".lit-tags{display:flex;flex-wrap:wrap;gap:0.35rem;margin-bottom:0.65rem;}\n"
        + ".lit-tag{font-size:0.74rem;padding:0.12rem 0.5rem;border-radius:4px;background:var(--highlight,rgba(143,159,169,0.15));color:var(--secondary,#284b63);}\n"
        + ".lit-actions{display:flex;flex-wrap:wrap;gap:0.5rem;margin-bottom:0.55rem;}\n"
        + ".lit-btn{display:inline-block;font-size:0.8rem;padding:0.32rem 0.68rem;border-radius:5px;border:1px solid var(--lightgray,#ccc);background:var(--lightgray,#f2f2f2);color:var(--darkgray,#222) !important;text-decoration:none !important;cursor:pointer;}\n"
        + ".lit-btn:hover{filter:brightness(0.95);}\n"
        + ".lit-btn-primary{background:var(--secondary,#284b63);border-color:var(--secondary,#284b63);color:var(--light,#fff) !important;}\n"
        + ".lit-details{margin-top:0.45rem;font-size:0.86rem;color:var(--darkgray,#222);}\n"
        + ".lit-details summary{cursor:pointer;font-weight:600;color:var(--secondary,#284b63);}\n"
        + ".lit-bib-pre{margin:0.45rem 0;padding:0.65rem;border-radius:6px;overflow-x:auto;font-size:0.78rem;background:var(--lightgray,#f4f4f4);color:var(--darkgray,#222);}\n"
        + ".lit-empty{display:none;padding:1rem;border-radius:6px;background:var(--lightgray,#f4f4f4);color:var(--darkgray,#222);font-size:0.9rem;}\n"
        + "</style>\n\n"
        + '<div id="lit-root">\n'
        + '<div class="lit-controls">\n'
        + '<input type="search" id="lit-search" placeholder="Buscar por título, autor, revista, tag ou @chave..." aria-label="Buscar referências" />\n'
        + f'<select id="lit-year-filter" aria-label="Filtrar por ano">{"".join(year_options)}</select>\n'
        + (f"{tag_filter_html}\n" if tag_filter_html else "")
        + '<button type="button" id="lit-reset" class="lit-btn">Limpar filtros</button>\n'
        + "</div>\n"
        + f'<div id="lit-count" class="lit-count">Exibindo {len(items)} de {len(items)} referências</div>\n'
        + f'<div id="lit-list">\n{cards_html}\n</div>\n'
        + '<div id="lit-empty" class="lit-empty">Nenhuma referência encontrada para os filtros selecionados.</div>\n'
        + "</div>\n\n"
        + "<script>\n"
        + "(function(){\n"
        + "  function initLitPage(){\n"
        + '    const root = document.getElementById("lit-root");\n'
        + '    if (!root || root.dataset.litInit === "1") return;\n'
        + '    root.dataset.litInit = "1";\n'
        + '    const searchInput = document.getElementById("lit-search");\n'
        + '    const yearSelect = document.getElementById("lit-year-filter");\n'
        + '    const tagSelect = document.getElementById("lit-tag-filter");\n'
        + '    const resetBtn = document.getElementById("lit-reset");\n'
        + '    const countEl = document.getElementById("lit-count");\n'
        + '    const emptyEl = document.getElementById("lit-empty");\n'
        + '    const cards = Array.from(root.querySelectorAll(".lit-card"));\n'
        + "    function applyFilters(){\n"
        + '      const q = (searchInput.value || "").trim().toLowerCase();\n'
        + "      const year = yearSelect.value;\n"
        + '      const tag = tagSelect ? tagSelect.value : "";\n'
        + "      let visible = 0;\n"
        + "      cards.forEach((card) => {\n"
        + "        const matchText = !q || card.dataset.search.includes(q);\n"
        + "        const matchYear = !year || card.dataset.year === year;\n"
        + '        const cardTags = card.dataset.tags ? card.dataset.tags.split("|") : [];\n'
        + "        const matchTag = !tag || cardTags.includes(tag);\n"
        + "        const show = matchText && matchYear && matchTag;\n"
        + '        card.style.display = show ? "" : "none";\n'
        + "        if (show) visible += 1;\n"
        + "      });\n"
        + "      countEl.textContent = `Exibindo ${visible} de ${cards.length} referências`;\n"
        + '      emptyEl.style.display = visible === 0 ? "block" : "none";\n'
        + "    }\n"
        + '    searchInput.addEventListener("input", applyFilters);\n'
        + '    yearSelect.addEventListener("change", applyFilters);\n'
        + '    if (tagSelect) tagSelect.addEventListener("change", applyFilters);\n'
        + '    resetBtn.addEventListener("click", () => {\n'
        + '      searchInput.value = "";\n'
        + '      yearSelect.value = "";\n'
        + '      if (tagSelect) tagSelect.value = "";\n'
        + "      applyFilters();\n"
        + "    });\n"
        + "    function copyWithFeedback(btn, text){\n"
        + "      navigator.clipboard.writeText(text).then(() => {\n"
        + "        const orig = btn.textContent;\n"
        + '        btn.textContent = "Copiado!";\n'
        + "        setTimeout(() => { btn.textContent = orig; }, 1400);\n"
        + "      });\n"
        + "    }\n"
        + '    root.querySelectorAll(".lit-copy-cite").forEach((btn) => {\n'
        + '      btn.addEventListener("click", () => copyWithFeedback(btn, btn.dataset.copy));\n'
        + "    });\n"
        + '    root.querySelectorAll(".lit-copy-bib").forEach((btn) => {\n'
        + '      btn.addEventListener("click", () => {\n'
        + "        const pre = btn.previousElementSibling;\n"
        + "        if (pre) copyWithFeedback(btn, pre.textContent);\n"
        + "      });\n"
        + "    });\n"
        + "  }\n"
        + "  if (!window.__litNavBound){\n"
        + "    window.__litNavBound = true;\n"
        + '    document.addEventListener("nav", initLitPage);\n'
        + "  }\n"
        + "  initLitPage();\n"
        + "})();\n"
        + "</script>\n"
    )


def main() -> None:
    OUT_MD_PATH.parent.mkdir(parents=True, exist_ok=True)
    items = load_bib_entries(BIB_PATH)
    OUT_MD_PATH.write_text(render_markdown(items), encoding="utf-8")
    print(f"Gerado: {OUT_MD_PATH} ({len(items)} referências processadas)")


if __name__ == "__main__":
    main()
