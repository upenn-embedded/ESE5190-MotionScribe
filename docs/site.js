const header = document.querySelector(".site-header");
const menu = document.querySelector(".menu-toggle");
const nav = document.querySelector("#site-nav");
const navLinks = [...nav.querySelectorAll("a")];

function setMenu(open) {
  menu.setAttribute("aria-expanded", String(open));
  menu.querySelector("span").textContent = open ? "−" : "+";
  nav.toggleAttribute("data-collapsed", !open);
}

header.dataset.enhanced = "";
menu.hidden = false;
setMenu(false);
menu.addEventListener("click", () => setMenu(menu.getAttribute("aria-expanded") === "false"));
nav.addEventListener("click", (event) => {
  if (event.target.closest("a")) setMenu(false);
});
header.addEventListener("keydown", (event) => {
  if (event.key === "Escape" && menu.getAttribute("aria-expanded") === "true") {
    setMenu(false);
    menu.focus();
  }
});

if ("IntersectionObserver" in window) {
  const activeSections = new IntersectionObserver((entries) => {
    const visible = entries.find((entry) => entry.isIntersecting);
    for (const link of navLinks) {
      if (visible && link.hash === "#" + visible.target.id) {
        link.setAttribute("aria-current", "location");
      } else if (visible || entries.some((entry) => link.hash === "#" + entry.target.id)) {
        link.removeAttribute("aria-current");
      }
    }
  }, { rootMargin: "-20% 0px -60% 0px" });
  for (const link of navLinks) activeSections.observe(document.getElementById(link.hash.slice(1)));
}

const lightbox = document.querySelector("#lightbox");
if (typeof lightbox.showModal === "function") {
  const enlarged = lightbox.querySelector("img");
  for (const link of document.querySelectorAll("a.zoom")) {
    link.addEventListener("click", (event) => {
      if (event.metaKey || event.ctrlKey || event.shiftKey || event.altKey) return;
      event.preventDefault();
      enlarged.src = link.href;
      enlarged.alt = link.querySelector("img")?.alt ?? link.dataset.alt ?? "";
      lightbox.showModal();
    });
  }
  lightbox.addEventListener("click", (event) => {
    if (event.target === lightbox) lightbox.close();
  });
  lightbox.addEventListener("close", () => {
    if (!lightbox.open) enlarged.removeAttribute("src");
  });
}

const strokeDemo = document.querySelector("[data-stroke-demo]");
const replayStroke = strokeDemo.querySelector("[data-replay-stroke]");
const motionPreference = window.matchMedia("(prefers-reduced-motion: reduce)");

function updateMotionControls() {
  replayStroke.hidden = motionPreference.matches;
  if (motionPreference.matches) strokeDemo.classList.remove("is-replaying");
}

updateMotionControls();
motionPreference.addEventListener("change", updateMotionControls);
replayStroke.addEventListener("click", () => {
  strokeDemo.classList.remove("is-replaying");
  void strokeDemo.offsetWidth;
  strokeDemo.classList.add("is-replaying");
});

strokeDemo.querySelector("li:last-child .stroke-ink").addEventListener("animationend", () => {
  strokeDemo.classList.remove("is-replaying");
});

const finalVideo = document.querySelector("#final-video");
const finalVideoSource = finalVideo?.dataset.videoSrc?.trim();

if (finalVideoSource) {
  let url;
  try {
    url = new URL(finalVideoSource, document.baseURI);
  } catch {
    // Leave the direct video link available if the embed URL is invalid.
  }

  const isWeb = url && (url.protocol === "https:" || (url.protocol === "http:" && location.protocol === "http:"));
  const isFilePreview = url?.protocol === "file:" && location.protocol === "file:";
  const isDirect = (isWeb || isFilePreview) && /\.mp4$/i.test(url.pathname);
  const isEmbed = url?.protocol === "https:" && (
    (["www.youtube-nocookie.com", "www.youtube.com"].includes(url.hostname)
      && /^\/embed\/[\w-]+$/.test(url.pathname))
    || (url.hostname === "drive.google.com" && /^\/file\/d\/[\w-]+\/preview$/.test(url.pathname))
  );

  if (isDirect || isEmbed) {
    const cover = finalVideo.querySelector(".video-cover");
    const loadVideo = finalVideo.querySelector("[data-load-video]");
    const poster = finalVideo.dataset.videoPoster?.trim();
    const posterImage = finalVideo.querySelector(".video-poster");
    finalVideo.querySelector("h3").hidden = true;
    if (poster) {
      posterImage.addEventListener("load", () => {
        finalVideo.classList.add("has-video-poster");
      }, { once: true });
      posterImage.hidden = false;
      posterImage.src = poster;
    }
    loadVideo.hidden = false;
    loadVideo.addEventListener("click", () => {
      const player = document.createElement(isDirect ? "video" : "iframe");
      if (isDirect) {
        player.src = url.href;
        player.controls = true;
        player.playsInline = true;
        player.preload = "metadata";
        player.setAttribute("aria-label", "Final MotionScribe demonstration");
        if (poster) player.poster = poster;
      } else {
        player.src = url.origin + url.pathname;
        player.title = "Final MotionScribe demonstration";
        player.allow = "encrypted-media; picture-in-picture; fullscreen";
        player.allowFullscreen = true;
      }
      player.tabIndex = 0;
      cover.replaceWith(player);
      player.focus();
    }, { once: true });
  }
}
