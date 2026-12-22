import { themes as prismThemes } from 'prism-react-renderer';
import type { Config } from '@docusaurus/types';
import type * as Preset from '@docusaurus/preset-classic';

// This runs in Node.js - Don't use client-side code here (browser APIs, JSX...)
const config: Config = {
  title: 'refx',
  tagline: 'Compile-time safe C++ library for accurate coordinate transformations and navigation in mobile robotics.',
  favicon: 'img/favicon.svg',

  // Future flags, see https://docusaurus.io/docs/api/docusaurus-config#future
  future: {
    v4: true, // Improve compatibility with the upcoming Docusaurus v4
  },

  // Served by GitHub Pages from this repository
  url: 'https://mosaico-labs.github.io',
  baseUrl: '/refx/',

  organizationName: 'mosaico-labs',
  projectName: 'refx',

  onBrokenLinks: 'throw',

  i18n: {
    defaultLocale: 'en',
    locales: ['en'],
  },

  stylesheets: [
    {
      href: 'https://fonts.googleapis.com/css2?family=JetBrains+Mono:wght@400;700&display=swap',
      type: 'text/css',
    },
    {
      href: 'https://fonts.googleapis.com/css2?family=Space+Grotesk:wght@300;400;500;600;700&display=swap',
      type: 'text/css',
    },
    {
      href: 'https://fonts.googleapis.com/css2?family=Noto+Sans:wght@300;400;500;600;700&display=swap',
      type: 'text/css',
    },
  ],

  // Also emits a raw .md for every page, used by the "Markdown" button on each doc
  plugins: [[
    'docusaurus-plugin-llms',
    {
      generateLLMsTxt: true,
      generateLLMsFullTxt: true,
      generateMarkdownFiles: true,
    }
  ]],

  presets: [
    [
      'classic',
      {
        docs: {
          sidebarPath: './sidebars.ts',
          routeBasePath: '/',
          breadcrumbs: false,
        },
        blog: false,
        theme: {
          customCss: './src/css/custom.css',
        },
      } satisfies Preset.Options,
    ],
  ],

  markdown: {
    hooks: {
      onBrokenMarkdownLinks: 'warn',
    },
  },

  themeConfig: {
    colorMode: {
      defaultMode: 'dark',
      disableSwitch: true,
      respectPrefersColorScheme: false,
    },
    navbar: {
      title: 'refx',
      logo: {
        alt: 'refx',
        src: 'img/favicon.svg',
      },
      items: [
        {
          href: 'https://github.com/mosaico-labs/refx',
          label: 'GitHub',
          position: 'right',
        },
      ],
    },
    footer: {
      style: 'dark',
      links: [
        {
          items: [
            { label: 'Mosaico', href: 'https://mosaico.dev' },
            { label: 'llms.txt', href: 'pathname:///refx/llms.txt' },
            { label: 'llms-full.txt', href: 'pathname:///refx/llms-full.txt' },
          ],
        },
      ],
      copyright: `© ${new Date().getFullYear()} Dilica S.r.l.`,
    },
    prism: {
      additionalLanguages: ['bash', 'cmake', 'diff'],
      theme: prismThemes.palenight,
      darkTheme: prismThemes.vsDark,
    },
  } satisfies Preset.ThemeConfig,
};

export default config;
