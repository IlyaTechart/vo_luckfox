/**
 * @file docs.js
 * @brief Вкладка «Документация»: список docs/*.md и показ выбранного.
 * Веб-интерфейс vo_luckfox; файлы подключаются по порядку в templates/index.html и делят общие
 * переменные и функции (обычные скрипты, не модули).
 */
"use strict";

// ---------------- Документация ----------------
let docCur = "";
async function loadDocs() {
  const list = await (await fetch("/api/docs")).json();
  const box = $("#doc-list");
  box.innerHTML = "";
  for (const d of list) {
    const el = document.createElement("div");
    el.className = "list-item" + (d.name === docCur ? " sel" : "");
    el.innerHTML = "<b></b><br><span class='muted small'></span>";
    el.querySelector("b").textContent = d.title;
    el.querySelector("span").textContent = d.name + ".md · " + d.time;
    el.addEventListener("click", () => showDoc(d.name));
    box.appendChild(el);
  }
  if (docCur) showDoc(docCur);
  else if (list.length) showDoc(list[0].name);
}
async function showDoc(name) {
  docCur = name;
  $$("#doc-list .list-item").forEach((x) => x.classList.toggle("sel", x.textContent.includes(name + ".md")));
  const d = await (await fetch("/api/doc/" + encodeURIComponent(name))).json();
  $("#doc-body").innerHTML = d.html;
  $("#doc-body").scrollTop = 0;
  window.scrollTo({ top: 0 });
  history.replaceState(null, "", "#docs/" + name);     // ссылку на документ можно скопировать
}
