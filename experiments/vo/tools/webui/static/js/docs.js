/**
 * @file docs.js
 * @brief Справочник, исследования и архив во вкладке документации.
 */
"use strict";

let docCur = "";

/** Показывает каталог. Архив и отчёты можно раскрыть отдельно. */
async function loadDocs() {
  const list = await (await fetch("/api/docs")).json();
  const box = $("#doc-list");
  box.replaceChildren();
  const groups = new Map();
  for (const d of list) {
    if (!groups.has(d.section)) {
      const group = document.createElement("details");
      const title = document.createElement("summary");
      title.textContent = d.section;
      group.open = groups.size === 0;
      group.appendChild(title);
      box.appendChild(group);
      groups.set(d.section, group);
    }
    const link = document.createElement("a");
    link.className = "list-item";
    link.dataset.doc = d.name;
    link.href = "#docs/" + d.name;
    link.textContent = d.title;
    link.title = d.path;
    groups.get(d.section).appendChild(link);
  }
  if (list.length) await showDoc(docCur || list[0].name);
}

/** Открывает документ по постоянному имени и раскрывает его раздел. */
async function showDoc(name) {
  docCur = name;
  const d = await (await fetch("/api/doc/" + encodeURIComponent(name))).json();
  if (docCur !== name) return;
  docCur = d.name || name;
  for (const link of $$("#doc-list [data-doc]")) {
    const active = link.dataset.doc === docCur;
    link.classList.toggle("sel", active);
    if (active) link.parentElement.open = true;
  }
  $("#doc-body").innerHTML = d.html;
  $("#doc-body").scrollTop = 0;
  window.scrollTo({ top: 0 });
  history.replaceState(null, "", "#docs/" + docCur);
}

$("#tab-docs").addEventListener("click", (event) => {
  const link = event.target.closest('a[href^="#docs/"]');
  if (!link || event.ctrlKey || event.metaKey || event.shiftKey || event.altKey) return;
  event.preventDefault();
  showDoc(link.hash.slice(6));
});
