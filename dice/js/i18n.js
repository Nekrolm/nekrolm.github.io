// Interface strings, English and Russian.

const STRINGS = {
  en: {
    title: 'Dice Tray',
    home: 'Back to the home page',
    modeLabel: 'Roll mode',
    classic: 'Classic',
    physics: 'Physics',
    roll: 'Roll',
    dice: 'Die',
    skins: 'Die style',
    history: 'Previous rolls',
    help: 'How this mode works',
    helpPhysics: 'How the simulation works',
    helpClassic: 'How the classic roll works',
    close: 'Close',
    lang: 'Language: English. Switch to Russian',
    hintClassic: 'Tap the tray or press Roll',
    hintPhysics: 'Touch, swipe and let go to throw the die',
    rolling: 'Rolling',
    result: (die, value) => `${die}: ${value}`,
    nat20: 'Natural 20!',
    nat1: 'Natural 1…',
    noWebgl: 'This page needs WebGL, which is not available in this browser.',
    skin: { obsidian: 'Obsidian', ruby: 'Ruby', sapphire: 'Sapphire', amethyst: 'Amethyst', bone: 'Bone' },
  },
  ru: {
    title: 'Трей для кубов',
    home: 'На главную страницу',
    modeLabel: 'Режим броска',
    classic: 'Классика',
    physics: 'Физика',
    roll: 'Бросить',
    dice: 'Кость',
    skins: 'Стиль кости',
    history: 'Предыдущие броски',
    help: 'Как устроен этот режим',
    helpPhysics: 'Как устроена симуляция',
    helpClassic: 'Как устроен классический бросок',
    close: 'Закрыть',
    lang: 'Язык: русский. Переключить на английский',
    hintClassic: 'Коснитесь трея или нажмите «Бросить»',
    hintPhysics: 'Коснитесь, проведите и отпустите, чтобы бросить кость',
    rolling: 'Бросок',
    result: (die, value) => `${die}: ${value}`,
    nat20: 'Натуральная 20!',
    nat1: 'Натуральная 1…',
    noWebgl: 'Этой странице нужен WebGL, а в этом браузере он недоступен.',
    skin: { obsidian: 'Обсидиан', ruby: 'Рубин', sapphire: 'Сапфир', amethyst: 'Аметист', bone: 'Кость' },
  },
};

let lang = 'en';

export function initLang(saved) {
  if (saved === 'en' || saved === 'ru') lang = saved;
  else lang = (navigator.language || 'en').toLowerCase().startsWith('ru') ? 'ru' : 'en';
  return lang;
}
export const getLang = () => lang;
export function setLang(l) {
  lang = l;
}
export function t(key, ...args) {
  const v = key.split('.').reduce((o, k) => (o ? o[k] : undefined), STRINGS[lang]);
  return typeof v === 'function' ? v(...args) : v;
}

/** Fill every element carrying data-i18n / data-i18n-label with the current language. */
export function applyI18n(root = document) {
  document.documentElement.lang = lang;
  for (const el of root.querySelectorAll('[data-i18n]')) el.textContent = t(el.dataset.i18n);
  for (const el of root.querySelectorAll('[data-i18n-label]')) {
    el.setAttribute('aria-label', t(el.dataset.i18nLabel));
    el.title = t(el.dataset.i18nLabel);
  }
}
