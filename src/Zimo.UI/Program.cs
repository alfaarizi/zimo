using Microsoft.AspNetCore.Components.WebAssembly.Hosting;
using Microsoft.FluentUI.AspNetCore.Components;
using Zimo.UI;
using Zimo.UI.Persistence;

var builder = WebAssemblyHostBuilder.CreateDefault(args);
builder.RootComponents.Add<App>("#app");

builder.Services.AddFluentUIComponents();
builder.Services.AddSingleton<LocalStorage>();

await builder.Build().RunAsync();
